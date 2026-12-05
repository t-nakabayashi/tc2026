"""Aの手動退出後の復帰を、ROS・DDSと走行指令を使わず検証する。"""

import copy
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'route_manager'))
from manager_core import (FollowerStateUpdate, Pose2D, RouteManagerCore,
                          RouteImageData, RouteModel, VersionMM, WaypointLite)
from resume_guard import ResumeGuard


def route():
    specs = [('start', True, -8), ('E04', True, -3), ('G', True, 0),
             ('O2', False, 6.6), ('O11', False, 100), ('G', False, 0),
             ('WP0739', True, 0.5), ('next', True, 2)]
    return RouteModel([WaypointLite(label=label, index=i, pose=Pose2D(x, 0),
                                    segment_is_fixed=fixed, line_stop=label == 'E04')
                       for i, (label, fixed, x) in enumerate(specs)],
                      VersionMM(1), current_index=3, current_label='O2')


@pytest.fixture
def core():
    publications = []
    c = RouteManagerCore(lambda *_: None, lambda *_: None, lambda *_: None,
                         lambda *_: None, task_a_enabled=True,
                         task_a_entry_label='E04', task_a_exit_label='WP0739',
                         publish_task_a_recovery=publications.append)
    c._accept_route(route(), log_prefix='test', source='planner')
    c.test_publications = publications
    yield c
    c.loop.call_soon_threadsafe(c.loop.stop)
    c._loop_thread.join(2)
    c.loop.close()


def receive(guard, *, version=100, x=.5, linear=0., angular=0., lateral=0.,
            command_linear=0., command_angular=0., frame='map'):
    header = NS(frame_id=frame, stamp=NS(sec=10, nanosec=0))
    guard.drive(NS(header=header, mode=2, output_linear_x=command_linear,
                   output_angular_z=command_angular, auto_resume_pending=False))
    guard.odom(NS(header=header, twist=NS(twist=NS(
        linear=NS(x=linear, y=lateral), angular=NS(z=angular)))))
    guard.pose(NS(header=header, pose=NS(pose=NS(position=NS(x=x, y=0.)))))
    guard.follower(NS(header=header, route_version=version, state='IDLE',
                      target_valid=False, active_waypoint_index=6))


def fresh_guard(**kwargs):
    guard = ResumeGuard(clock=lambda: 10., ros_clock=lambda: 10.)
    receive(guard, **kwargs)
    return guard


def attempt(core, *, version=100, index=6, guard=None):
    guard = guard or fresh_guard()
    return core.run_async(core.resume_task_a_exit(version, index,
                          guard.check_task_a_exit, lambda *_: '')).result(2)


def test_prepare_exit_retains_route_waits_for_manual_start_and_marks_failure(core):
    original = copy.deepcopy(core.route_model)
    assert core.task_a_recovery_snapshot()['available']
    assert attempt(core).success
    selected = core.route_model
    assert selected.waypoints == original.waypoints
    assert selected.current_index == 6
    assert selected.current_label == 'WP0739'
    assert selected.waypoints[selected.current_index].segment_is_fixed
    assert all(wp.segment_is_fixed for wp in selected.waypoints[selected.current_index:])
    assert selected.require_manual_start
    assert selected.version.to_int() == 101
    assert core.current_status == 'idle'
    assert core.fsm.state == core.fsm.S_ACTIVE
    snapshot = core.test_publications[-1]
    assert snapshot['outcome'] == 'failed' and not snapshot['available']
    assert snapshot['route_version'] == 101
    assert not attempt(core, version=101, guard=fresh_guard(version=101)).success
    assert not core.run_async(core.select_start(101, 3, lambda *_: '')).result(2).success
    assert core.route_model is selected


@pytest.mark.parametrize('mutation', ['off', 'empty_exit', 'missing_exit', 'duplicate_exit',
                                      'variable_exit', 'variable_after_exit', 'duplicate_entry',
                                      'missing_entry', 'no_variable'])
def test_invalid_configuration_rejects_without_mutation(core, mutation):
    if mutation == 'off':
        core.task_a_enabled = False
    elif mutation == 'empty_exit':
        core.task_a_exit_label = ''
    elif mutation == 'missing_exit':
        core.task_a_exit_label = 'missing'
    elif mutation == 'duplicate_exit':
        core.route_model.waypoints[7].label = 'WP0739'
    elif mutation == 'variable_exit':
        core.route_model.waypoints[6].segment_is_fixed = False
    elif mutation == 'variable_after_exit':
        core.route_model.waypoints[7].segment_is_fixed = False
    elif mutation == 'duplicate_entry':
        core.route_model.waypoints[0].label = 'E04'
    elif mutation == 'missing_entry':
        core.task_a_entry_label = 'missing'
        core._task_a_entered = False
    else:
        for wp in core.route_model.waypoints:
            wp.segment_is_fixed = True
    original = core.route_model
    assert not attempt(core).success
    assert core.route_model is original
    assert core.task_a_recovery_snapshot()['outcome'] == 'not_attempted'


@pytest.mark.parametrize('version,index', [(99, 6), (100, 3), (100, -1), (100, 99)])
def test_stale_generation_or_wrong_index_rejected(core, version, index):
    original = core.route_model
    assert not attempt(core, version=version, index=index).success
    assert core.route_model is original


@pytest.mark.parametrize('axis', ['linear', 'angular', 'lateral', 'command_linear', 'command_angular'])
@pytest.mark.parametrize('speed', [.031, -.031, float('nan')])
def test_each_measured_or_commanded_motion_is_rejected(core, axis, speed):
    assert not attempt(core, guard=fresh_guard(**{axis: speed})).success


@pytest.mark.parametrize('x,allowed', [(3.5, True), (3.500001, True), (6.6, True), (110., True),
                                      (float('nan'), False)])
def test_exit_uses_valid_pose_without_distance_limit(core, x, allowed):
    assert attempt(core, guard=fresh_guard(x=x)).success == allowed


def test_stale_inputs_wrong_frame_and_follower_generation_are_rejected(core):
    for guard in (ResumeGuard(), fresh_guard(version=99), fresh_guard(frame='odom')):
        assert not attempt(core, guard=guard).success
    guard = ResumeGuard(clock=lambda: 10., ros_clock=lambda: 12.)
    receive(guard)
    assert not attempt(core, guard=guard).success


def test_entry_and_exit_progress_disable_invalid_operations(core):
    core._task_a_entered = False
    core.route_model.current_index = 0
    core._update_task_a_progress()
    assert not attempt(core).success
    for index in (1, 3, 6):
        core.run_async(core.on_follower_state_update(FollowerStateUpdate(
            route_version=100, state='RUNNING', active_waypoint_index=index,
            active_waypoint_label=core.route_model.waypoints[index].label))).result(2)
        assert core.task_a_recovery_snapshot()['available'] == (index < 6)
    assert not attempt(core).success
    assert not core.run_async(core.select_start(100, 3, lambda *_: '')).result(2).success


def test_geometry_update_resolves_exit_index_and_retains_entered_state(core):
    updated = route()
    updated.version = VersionMM(2)
    updated.waypoints = updated.waypoints[3:]
    updated.current_index = 0
    core._accept_route(updated, log_prefix='replan', source='planner')
    snapshot = core.task_a_recovery_snapshot()
    assert snapshot['available'] and snapshot['exit_index'] == 3
    assert snapshot['route_version'] == 200
    assert attempt(core, version=200, index=3, guard=fresh_guard(version=200)).success


def test_failed_exit_rejects_planner_reentry_and_stale_progress(core):
    assert attempt(core).success
    selected = core.route_model
    late = FollowerStateUpdate(route_version=100, state='RUNNING', active_waypoint_index=3)
    assert not core.run_async(core.on_follower_state_update(late)).result(2).success
    async def update(*_):
        rebuilt = route()
        rebuilt.version = VersionMM(2)
        return NS(success=True, route=rebuilt)
    core._planner_update = update
    assert not core.run_async(core._try_update_route(reason='explicit_update')).result(2)
    assert core.route_model is selected
    assert core.task_a_recovery_snapshot()['outcome'] == 'failed'


def test_replan_serialization_rejects_recovery(core):
    async def locked_attempt():
        async with core.fsm._lock:
            return await core.resume_task_a_exit(100, 6, lambda *_: '', lambda *_: '')
    assert not core.run_async(locked_attempt()).result(2).success


def test_old_command_is_cleared_before_preparation_is_reported_ready(core):
    guard = fresh_guard(command_linear=.5, command_angular=.2)
    assert guard.prepare_task_a_exit(core.route_model, 6) == ''
    confirmations = []
    def confirm(selected, index):
        confirmations.append(core.task_a_recovery_snapshot()['recovery_state'])
        assert core.fsm._lock.locked()
        if len(confirmations) == 1:
            assert guard.confirm_task_a_exit(selected, index)
            receive(guard, version=101)
            return 'new route pending'
        return guard.confirm_task_a_exit(selected, index)
    result = core.run_async(core.resume_task_a_exit(
        100, 6, guard.prepare_task_a_exit, confirm)).result(2)
    assert result.success
    assert confirmations == ['waiting_for_stop', 'waiting_for_stop']
    assert core.task_a_recovery_snapshot()['recovery_state'] == 'ready'


@pytest.mark.parametrize('field,value', [('state', 'RUNNING'), ('target_valid', True),
                                        ('active_waypoint_index', 3), ('route_version', 99)])
def test_confirmation_requires_new_idle_targetless_exit_state(core, field, value):
    guard = fresh_guard()
    assert guard.prepare_task_a_exit(core.route_model, 6) == ''
    receive(guard)
    setattr(guard._samples['follower'][1], field, value)
    assert guard.confirm_task_a_exit(core.route_model, 6)


def test_ack_timeout_keeps_manual_hold_and_retry_does_not_reapply(core):
    guard = fresh_guard(command_linear=.5)
    core._task_a_confirmation_timeout_sec = .01
    result = core.run_async(core.resume_task_a_exit(
        100, 6, guard.prepare_task_a_exit, guard.confirm_task_a_exit)).result(2)
    assert not result.success and '設定済み' in result.message
    selected = core.route_model
    assert selected.version.to_int() == 101 and selected.require_manual_start
    snapshot = core.task_a_recovery_snapshot()
    assert snapshot['available'] and snapshot['recovery_state'] == 'unconfirmed'
    assert not core.run_async(core.select_start(101, 7, lambda *_: '')).result(2).success
    receive(guard, version=101)
    def retry_confirm(selected, index):
        receive(guard, version=101)
        return guard.confirm_task_a_exit(selected, index)
    result = core.run_async(core.resume_task_a_exit(
        101, 6, guard.prepare_task_a_exit, retry_confirm)).result(2)
    assert result.success
    assert core.route_model is selected and selected.version.to_int() == 101
    assert core.task_a_recovery_snapshot()['recovery_state'] == 'ready'


def test_confirmation_requires_post_request_motion_samples(core):
    guard = fresh_guard()
    assert guard.prepare_task_a_exit(core.route_model, 6) == ''
    guard.follower(guard._samples['follower'][1])
    assert '更新' in guard.confirm_task_a_exit(core.route_model, 6)
    guard.drive(guard._samples['drive'][1])
    assert '更新' in guard.confirm_task_a_exit(core.route_model, 6)
    guard.odom(guard._samples['odom'][1])
    assert guard.confirm_task_a_exit(core.route_model, 6) == ''


def test_only_successful_new_mission_resets_failure(core):
    assert attempt(core).success
    core._initial_start, core._initial_goal, core._initial_checkpoints = '', '', []
    async def failed_get(*_):
        return NS(success=False, message='planner unavailable')
    core._planner_get = failed_get
    assert not core.run_async(core._cb_get_route(None)).result(2).success
    assert core.task_a_recovery_snapshot()['outcome'] == 'failed'
    async def new_mission(*_):
        new = route()
        new.current_index = 0
        new.version = VersionMM(2)
        new.route_image = RouteImageData(height=1, width=1, data=b'\x00')
        return NS(success=True, route=new)
    core._planner_get = new_mission
    assert core.run_async(core._cb_get_route(None)).result(2).success
    snapshot = core.task_a_recovery_snapshot()
    assert snapshot['outcome'] == 'not_attempted'
    assert snapshot['recovery_state'] == 'none'
    assert not snapshot['entered'] and not snapshot['past_exit']


def test_production_route_adapter_and_follower_clear_old_target_and_start_at_fixed_exit(core):
    from route_manager.route_manager_node import core_route_to_ros
    from route_follower.route_follower_node import FollowerCore, RouteFollowerNode, FollowerStatus
    from builtin_interfaces.msg import Time
    logger = NS(info=lambda *_: None)
    follower = NS(core=FollowerCore(logger), start_immediately=True, get_logger=lambda: logger)
    follower._yaw_from_quat = MethodType(RouteFollowerNode._yaw_from_quat, follower)
    follower.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: Time(sec=10)))
    follower._manual_start_stamp = Time()
    follower._compute_active_target_distance = lambda _: 0.
    follower._last_state_log_time = float('inf')
    messages = []
    follower.pub_state = NS(publish=messages.append)
    RouteFollowerNode._on_route(follower, core_route_to_ros(core.route_model))
    follower.core.tick()
    assert follower.core.status == FollowerStatus.RUNNING
    follower.core.update_control_inputs(manual_start=True, sig_recog=1)
    guard = fresh_guard(command_linear=.5)
    def deliver(selected):
        RouteFollowerNode._on_route(follower, core_route_to_ros(selected))
        output = follower.core.tick()
        assert follower.core.status == FollowerStatus.IDLE
        assert follower.core.index == 6
        RouteFollowerNode._handle_state_publish(follower, output)
        assert messages[-1].state == 'IDLE' and not messages[-1].target_valid
        receive(guard, version=selected.version.to_int())
        guard.follower(messages[-1])
    core._publish_active_route = deliver
    result = core.run_async(core.resume_task_a_exit(
        100, 6, guard.prepare_task_a_exit, guard.confirm_task_a_exit)).result(2)
    assert result.success
    follower.core.tick()
    assert follower.core.status == FollowerStatus.IDLE
    follower.core.update_control_inputs(manual_start=True)
    follower.core.tick()
    assert follower.core.status == FollowerStatus.RUNNING
    assert follower.core.get_current_waypoint_label() == 'WP0739'
    assert core.route_model.waypoints[follower.core.index].segment_is_fixed
