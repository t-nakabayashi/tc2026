from dataclasses import replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest
from PyQt5 import QtWidgets

from robot_console.core.console_core import ConsoleCore
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.launch_profile import LaunchProfileStore
from robot_console.core.snapshot_model import ConsoleSnapshot, FollowerView, LocalizationStateView, RouteView, RouteWaypointView
from robot_console.core.task_a_recovery import recovery_target, recovery_start_blocked
from robot_console.ui_qt.widgets.manual_ops_card import ManualOpsCard


def scene():
    return ConsoleSnapshot(
        task_a_recovery=dict(enabled=True, available=True, route_version=10, exit_index=2,
                             exit_label='TASK_A_EXIT', outcome='not_attempted', recovery_state='none'),
        route_state=RouteView(route_version=10, geometry_version=10, frame_id='map', waypoints=[
            RouteWaypointView(index=0, label='G', x_m=0., y_m=0.),
            RouteWaypointView(index=1, label='O11', x_m=50., y_m=0.),
            RouteWaypointView(index=2, label='TASK_A_EXIT', x_m=1., y_m=0.)]),
        localization_state=LocalizationStateView(x_m=0., y_m=0., frame_id='map', enu_freshness=FreshnessLevel.OK),
        follower_state=FollowerView(route_version=10, state='RUNNING', active_waypoint_index=1,
                                    updated_at=datetime.now(timezone.utc)))


@pytest.mark.parametrize('invalid', ['unavailable', 'version', 'geometry', 'label', 'pose', 'frame', 'nonfinite', 'follower', 'index'])
def test_exit_target_rejects_stale_or_wrong_geometry(invalid):
    s = scene()
    assert recovery_target(s).index == 2
    if invalid == 'unavailable': s.task_a_recovery['available'] = False
    if invalid == 'version': s.task_a_recovery['route_version'] = 9
    if invalid == 'geometry': s.route_state.geometry_version = 9
    if invalid == 'label': s.task_a_recovery['exit_label'] = 'G'
    if invalid == 'pose': s.localization_state.enu_freshness = FreshnessLevel.STALE
    if invalid == 'frame': s.localization_state.frame_id = 'odom'
    if invalid == 'nonfinite': s.localization_state.x_m = float('inf')
    if invalid == 'follower': s.follower_state.updated_at -= timedelta(seconds=2)
    if invalid == 'index': s.task_a_recovery['exit_index'] = -1
    assert recovery_target(s) is None


@pytest.mark.parametrize('distance', [6.6, 110.])
def test_exit_target_from_current_position(distance):
    s = scene()
    s.localization_state.x_m = 1. + distance
    target = recovery_target(s)
    assert target.index == 2 and target.distance_m == pytest.approx(distance)


def make_core(monkeypatch):
    core = ConsoleCore(profile_store=LaunchProfileStore(Path(__file__).resolve().parents[2]/'config/node_launch_profiles.yaml'))
    s = scene()
    core._task_a_recovery = s.task_a_recovery
    core._route_state = s.route_state
    core._follower_state = s.follower_state
    core._localization_state = s.localization_state
    core.freshness.mark_received('localization.pose_enu')
    return core


def acknowledge(core):
    core._task_a_recovery = dict(core._task_a_recovery, route_version=11, outcome='failed', available=False, recovery_state='ready')
    core._route_state = replace(core._route_state, route_version=11, geometry_version=11)
    core._follower_state = replace(core._follower_state, route_version=11, active_waypoint_index=2, state='IDLE')


def test_dedicated_request_never_selects_generic_or_starts_and_waits_for_ack(monkeypatch):
    core = make_core(monkeypatch)
    calls, generic, starts = [], [], []
    core.resume_task_a_exit_client = lambda *args: calls.append(args)
    core.select_route_start_client = lambda *args: generic.append(args)
    core.bind_publishers(manual_start=starts.append)
    core.resume_task_a_exit()
    core.resume_task_a_exit()
    core.send_manual_start(True)
    core.select_route_start(10, 0)
    assert calls == [(10, 2)] and not generic and not starts
    result = core.build_snapshot().route_resume
    assert result['index'] == 0 and result['expected_version'] == 10
    assert not result['pending'] and not result['success']
    assert 'A出口復帰' in result['message']
    core.complete_task_a_exit(True, '設定済み', 11)
    core.send_manual_start(True)
    assert not starts
    acknowledge(core)
    core.send_manual_start(True)
    assert starts == [True]
    core._follower_state = replace(core._follower_state, state='RUNNING', active_waypoint_index=3)
    assert not recovery_start_blocked(core.build_snapshot())


def test_timeout_keeps_start_blocked_until_failed_exit_is_received(monkeypatch):
    core = make_core(monkeypatch)
    core.resume_task_a_exit_client = lambda *args: None
    core.resume_task_a_exit()
    core.complete_task_a_exit(False, 'timeout', 0, uncertain=True)
    assert recovery_start_blocked(core.build_snapshot())
    acknowledge(core)
    assert not recovery_start_blocked(core.build_snapshot())


def test_applied_but_unconfirmed_exit_allows_verification_retry_and_blocks_start(monkeypatch):
    core = make_core(monkeypatch)
    calls = []
    core.resume_task_a_exit_client = lambda *args: calls.append(args)
    core.resume_task_a_exit()
    core.complete_task_a_exit(False, '停止未確認', 11)
    acknowledge(core)
    core._task_a_recovery.update(available=True, recovery_state='unconfirmed')
    assert recovery_start_blocked(core.build_snapshot())
    core.resume_task_a_exit()
    assert calls == [(10, 2), (11, 2)]
    assert recovery_start_blocked(core.build_snapshot())


def test_malformed_latched_state_disables_recovery(monkeypatch):
    core = make_core(monkeypatch)
    core.update_task_a_recovery(SimpleNamespace(data='[]'))
    assert core.build_snapshot().task_a_recovery == {}


def test_typed_recovery_fields_reach_snapshot_without_message_objects(monkeypatch):
    core = make_core(monkeypatch)
    fields = dict(scene().task_a_recovery, entry_label='E04', entered=True, past_exit=False, reason='')
    message = SimpleNamespace(header=SimpleNamespace(frame_id='map'), **fields)
    core.update_task_a_recovery(message)
    assert core.build_snapshot().task_a_recovery == fields
    message.available = False
    assert core.build_snapshot().task_a_recovery['available'] is True


def test_exit_does_not_race_an_existing_generic_start_request(monkeypatch):
    core = make_core(monkeypatch)
    calls = []
    core._route_resume = dict(pending=True)
    core.resume_task_a_exit_client = lambda *args: calls.append(args)
    core.resume_task_a_exit()
    assert not calls


@pytest.mark.parametrize('rtk,task_a,expected_launch', [('false', 'true', False), ('true', 'true', True), ('false', 'false', True)])
def test_launch_checks_a_bundle_and_localization(monkeypatch, rtk, task_a, expected_launch):
    from icart_bringup import recorded_route
    core = make_core(monkeypatch)
    inspections, launches = [], []
    monkeypatch.setattr(recorded_route, 'inspect_recorded_route', lambda path, **kw: inspections.append((path, kw)))
    monkeypatch.setattr(core.launch_manager, 'launch', lambda *a, **kw: launches.append(kw))
    core.request_launch('icart_icp_route', overrides=dict(route_directory='/test/route', rtk_primary=rtk,
                                                        task_a_enabled=task_a, record_bag='false'))
    assert bool(launches) is expected_launch
    if expected_launch:
        assert inspections == [('/test/route', dict(task_a_enabled=task_a == 'true'))]


def test_service_timeout_is_uncertain_and_uses_dedicated_client(monkeypatch):
    from robot_console.ros.console_node import RobotConsoleNode
    requests, results = [], []
    class Future:
        cancelled = False
        def done(self): return False
        def cancel(self): self.cancelled = True
    future = Future()
    node = SimpleNamespace(
        _core=SimpleNamespace(complete_task_a_exit=lambda *a, **kw: results.append((a, kw))),
        _task_a_exit_client=SimpleNamespace(service_is_ready=lambda: True,
            call_async=lambda req: requests.append(req) or future))
    RobotConsoleNode._resume_task_a_exit(node, 10, 2)
    assert requests[0].expected_route_version == 10 and requests[0].waypoint_index == 2
    node._task_a_exit_deadline = -1.
    RobotConsoleNode._check_task_a_exit(node)
    assert future.cancelled and results[-1][1] == dict(uncertain=True)
    assert node._task_a_exit_future is None


def test_card_shows_fixed_exit_action_and_blocks_start_while_pending():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    card = ManualOpsCard()
    s = scene()
    requests, starts = [], []
    card.task_a_exit_requested.connect(lambda: requests.append(True))
    card.manual_start_requested.connect(starts.append)
    card.update_localization_check(s)
    card.update_task_a_recovery(s)
    assert card._task_a_exit_button.isEnabled()
    assert 'ゲート出口' in card._task_a_exit_label.toPlainText()
    card._task_a_exit_button.click()
    assert requests == [True] and not starts
    s.task_a_resume = dict(pending=True, index=2)
    card.update_task_a_recovery(s)
    assert not card._start_button.isEnabled() and not card._task_a_exit_button.isEnabled()
    assert not card._nearby_button.isEnabled()
    card.close()


@pytest.mark.parametrize('rtk,available,allowed', [('false', True, False), ('true', False, False), ('true', True, True)])
def test_task_a_choice_requires_bundle_and_rtk(monkeypatch, rtk, available, allowed):
    from robot_console.ui_qt.launch_settings_tab import LaunchSettingsTab
    from icart_bringup import recorded_route
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    monkeypatch.setattr(recorded_route, 'inspect_recorded_route', lambda *a, **k: dict(task_a_available=available))
    tab = LaunchSettingsTab(profile_store=LaunchProfileStore(Path(__file__).resolve().parents[2]/'config/node_launch_profiles.yaml'))
    state = tab._states['icart_icp_route']
    state.override_inputs['rtk_primary'] = rtk
    choice = tab._build_argument_widget('icart_icp_route', state, 'task_a_enabled')
    assert choice.model().item(1).isEnabled() is allowed
    assert choice.itemData(0) == 'false' and choice.itemData(1) == 'true'
    choice.close()
    tab.close()
