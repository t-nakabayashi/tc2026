"""繰り返し失敗・再計画途絶でも経路を失わず、観測復旧後に回避を再試行する。"""

import math
from types import SimpleNamespace as NS

import pytest

from route_follower.follower_core import (
    AdviceDecision, FollowerCore, FollowerStatus, Pose, Route, Waypoint,
)


class Scenario:
    def __init__(self, monkeypatch, *, ai=True, queue=False, hints=True):
        self.now = 100.
        monkeypatch.setattr('route_follower.follower_core.time.time', lambda: self.now)
        self.core = FollowerCore(NS(info=lambda *_: None))
        self.core.use_ai_advice = ai
        assert not self.core.recovery_enabled
        waypoints = [Waypoint('target', Pose(10., 0.), left_open=2., right_open=2., line_stop=queue)]
        if queue:
            waypoints.append(Waypoint('signal', Pose(20., 0.), signal_stop=True))
        self.core.update_route(Route(1, waypoints))
        self.core.update_pose(Pose(0., 0.))
        self.core.tick()
        self.advance(2.2, hints=hints)

    def advance(self, seconds, *, blocked=True, hints=True, odom=True, speed=0.):
        target = self.now + seconds
        while self.now < target - 1e-8:
            self.now = min(target, self.now + .1)
            if odom:
                self.core.update_wheel_odometry(speed, 0.)
            if hints:
                self.core.update_hint_stat(blocked, .8, .9, True)
            self.output = self.core.tick()
            assert self.core.status != FollowerStatus.ERROR


@pytest.mark.parametrize('kind', ['fixed', 'unknown'])
def test_repeated_failed_maneuvers_retry_as_unknown_without_gpt_dependency(monkeypatch, kind):
    s = Scenario(monkeypatch)
    request = s.core.take_advice_request()
    assert request is not None
    s.core.submit_advice(AdviceDecision(action='avoid', obstacle_class=kind, confidence=.9),
                         context=request.context)
    original_confirmation = s.core._advice_stop_since
    for attempt in range(1, 9):
        confirmed = s.core._obstacle_retry_since if attempt > 1 else s.core._advice_stop_since
        if kind == 'unknown' or attempt > 1:
            delay = 10. if attempt > 1 else 20.
            remaining = confirmed + delay - s.now
            if remaining > .2:
                s.advance(remaining - .2)
            assert not s.core.avoid_active
            s.advance(.3)
            assert s.now - confirmed >= delay
        else:
            s.advance(.1)
        assert s.core.status == FollowerStatus.AVOIDING
        assert s.core.avoid_attempt_count == attempt
        assert s.core.route_active and s.core.index == 0
        assert s.core.reroute_request_context is None
        failure_deadline = s.now + 16.
        while s.core.status == FollowerStatus.AVOIDING and s.now < failure_deadline:
            s.advance(.1)
        assert s.core.status == FollowerStatus.WAITING_OBSTACLE
        assert s.core._advice_stop_since == original_confirmation
        assert not s.core.avoid_active and not s.core.avoid_subgoals
        assert s.core.last_target == Pose(10., 0.)
        assert s.core.take_advice_request() is None
        assert s.core._recovery_failures == attempt
        assert not s.core._recovery_required and not s.core._recovery_active
        assert not s.core.submit_advice(AdviceDecision(action='avoid'), context=request.context)


def test_no_space_keeps_retrying_until_width_returns_without_final_recovery(monkeypatch):
    s = Scenario(monkeypatch)
    s.core.route.waypoints[0].left_open = 0.
    s.core.route.waypoints[0].right_open = 0.
    s.core._retry_obstacle('no_space')
    s.advance(600.)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.route_active and s.core.index == 0
    assert s.core.last_stagnation_reason == 'no_space'
    assert not s.core.avoid_active and not s.core._recovery_required
    assert s.core.take_advice_request() is None

    s.core.route.waypoints[0].right_open = .6
    s.advance(s.core.obstacle_wait_until-s.now+.1)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.avoid_active and not s.core._recovery_active
    assert s.core.avoid_selected_side == 'right'
    assert s.core.take_advice_request() is None


@pytest.mark.parametrize('state', ['IDLE', 'WAITING_STOP', 'FINISHED'])
def test_default_configuration_rejects_gpt_recovery_test_mode(monkeypatch, state):
    s = Scenario(monkeypatch)
    s.core.status = getattr(FollowerStatus, state)
    assert not s.core.set_gpt_test_mode(True)[0]
    assert not s.core.gpt_test_mode and not s.core.recovery_enabled


@pytest.mark.parametrize('failure', ['no_response', 'failure'])
def test_repeated_replan_failure_or_timeout_keeps_route_and_retries(monkeypatch, failure):
    s = Scenario(monkeypatch, ai=False)
    for _ in range(5):
        s.core._enter_waiting_reroute()
        assert s.core.status == FollowerStatus.WAITING_REROUTE
        context = s.core.reroute_request_context
        if failure == 'failure':
            s.core.notify_reroute_failed('stop_waypoint_blocked')
        else:
            s.now = s.core.reroute_wait_deadline
            s.core.update_wheel_odometry(0., 0.)
            # 欠測中も期限判定が進む。復旧したら停止窓を再確認する。
            s.core.tick()
        assert s.core.status == FollowerStatus.WAITING_OBSTACLE
        assert s.core.route_active and s.core.route.version == 1 and s.core.index == 0
        assert s.core.reroute_request_context is None
        if s.core._obstacle_retry_after_avoidance:
            if s.core._obstacle_retry_since is None:
                s.advance(2.2)
            remaining = s.core._obstacle_retry_since + 10. - s.now
        else:
            remaining = s.core._advice_stop_since + 20. - s.now
        if remaining > .2:
            s.advance(remaining - .2)
            assert s.core.status == FollowerStatus.WAITING_OBSTACLE
        s.advance(2.3 if failure == 'no_response' else .3)
        assert s.core.status == FollowerStatus.AVOIDING
        assert s.core.route_active
        assert s.core.reroute_request_context is None
        assert context is not None
        s.advance(.1, speed=.2)
        s.advance(2.2)


@pytest.mark.parametrize('ai', [True, False])
def test_missing_hint_holds_and_new_clearance_resumes_immediately(monkeypatch, ai):
    s = Scenario(monkeypatch, ai=ai)
    s.core._retry_obstacle('no_hint')
    s.advance(90., hints=False)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert not s.core.avoid_active and s.core.take_advice_request() is None
    s.advance(.1, blocked=False)
    assert s.core.status == FollowerStatus.RUNNING
    assert s.core.route_active


@pytest.mark.parametrize('missing', ['hint', 'odom', 'motion'])
def test_retry_needs_fresh_hint_and_stopped_wheels(monkeypatch, missing):
    s = Scenario(monkeypatch)
    s.core._retry_obstacle('avoidance_failed')
    s.advance(30., hints=missing != 'hint', odom=missing != 'odom',
              speed=.2 if missing == 'motion' else 0.)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert not s.core.avoid_active and s.core.take_advice_request() is None
    s.advance(2.2)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.take_advice_request() is None


def test_replan_failure_is_unknown_and_lidar_recovery_does_not_restart_deadline(monkeypatch):
    s = Scenario(monkeypatch)
    limit = 20.
    s.core._enter_waiting_reroute()
    s.core.notify_reroute_failed('planner_unavailable')
    confirmed = s.core._advice_stop_since
    s.advance(limit + 5., hints=False)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.obstacle_wait_until == pytest.approx(confirmed + limit)
    assert not s.core.avoid_active
    assert s.core.take_advice_request() is None
    s.advance(.1)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core._advice_stop_since == confirmed


def test_front_clearing_resumes_even_while_replan_is_unanswered(monkeypatch):
    s = Scenario(monkeypatch)
    s.core._enter_waiting_reroute()
    s.advance(.1, blocked=False)
    assert s.core.status == FollowerStatus.RUNNING
    assert s.core.route_active and s.core.reroute_request_context is None


def test_front_clearing_while_replan_is_unanswered_cannot_release_arrived_stop(monkeypatch):
    s = Scenario(monkeypatch)
    s.core.route.waypoints[0].line_stop = True
    s.core._enter_waiting_reroute()
    s.core.update_pose(Pose(10., 0.))
    s.advance(.1, blocked=False)
    assert s.core.status in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP)
    assert s.core.index == 0


def test_waiting_for_replan_cannot_extend_unknown_deadline(monkeypatch):
    s = Scenario(monkeypatch)
    confirmed = s.core._advice_stop_since
    s.advance(5.)
    s.core._enter_waiting_reroute()
    assert s.core.reroute_wait_deadline == pytest.approx(confirmed + 20.)
    s.advance(10.)
    s.core.notify_reroute_failed('planner_timeout')
    assert s.core._advice_stop_since == confirmed
    s.advance(4.7)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    s.advance(.4)
    assert s.core.status == FollowerStatus.AVOIDING


def test_initial_hint_shortage_uses_unknown_deadline_from_stop_confirmation(monkeypatch):
    s = Scenario(monkeypatch, hints=False)
    limit = 20.
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    confirmed = s.core._advice_stop_since
    assert confirmed is not None and s.now - confirmed < .2
    s.advance(limit + 1., hints=False)
    assert s.core.obstacle_wait_until == pytest.approx(confirmed + limit)
    assert s.core.take_advice_request() is None
    assert not s.core.avoid_active
    s.advance(.1)
    assert s.core.status == FollowerStatus.AVOIDING


@pytest.mark.parametrize('ai', [True, False])
def test_non_ai_or_unanswered_retry_eventually_avoids(monkeypatch, ai):
    s = Scenario(monkeypatch, ai=ai)
    for attempt in range(1, 6):
        s.core._retry_obstacle('avoidance_failed')
        s.advance(.1)
        s.advance(20.1)
        assert s.core.status == FollowerStatus.AVOIDING
        assert s.core.avoid_attempt_count == attempt
        s.advance(.1, speed=.2)
        s.advance(2.2)


def test_retry_rechecks_changed_width_and_stop_boundary(monkeypatch):
    s = Scenario(monkeypatch)
    s.core._retry_obstacle('avoidance_failed')
    s.advance(.1)
    s.core.route.waypoints[0].left_open = 0.
    s.core.route.waypoints[0].right_open = 0.
    s.advance(20.1)
    assert not s.core.avoid_active and s.core.last_stagnation_reason == 'no_space'
    s.core.route.waypoints[0].right_open = .6
    s.advance(s.core.obstacle_wait_until-s.now+.1)
    assert s.core.avoid_active
    assert s.core.avoid_selected_side == 'right'
    assert s.core.avoid_selected_offset_m <= .6
    s.core._retry_obstacle('avoidance_failed')
    s.core.route.waypoints[0].line_stop = True
    s.core.route.waypoints[0].pose = Pose(1., 0.)
    s.advance(10.2)
    assert s.core.avoid_active
    assert all(pose.x <= .9+1e-9 for _,pose in s.core.avoid_subgoals)


@pytest.mark.parametrize('flag', ['line_stop', 'signal_stop'])
def test_retry_at_arrived_stop_obeys_stop_release(monkeypatch, flag):
    s = Scenario(monkeypatch)
    s.core._retry_obstacle('avoidance_failed')
    setattr(s.core.route.waypoints[0], flag, True)
    s.core.update_pose(Pose(10., 0.))
    s.advance(.1)
    assert s.core.status in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP)
    assert not s.core.avoid_active and s.core.take_advice_request() is None


def test_new_route_discards_retry_and_old_failure_cannot_stop_it(monkeypatch):
    s = Scenario(monkeypatch)
    s.core._retry_obstacle('avoidance_failed')
    s.core.update_route(Route(2, [Waypoint('new', Pose(20., 0.))], require_manual_start=True))
    s.advance(.1)
    s.core.notify_reroute_failed('old_failure')
    assert s.core.status == FollowerStatus.IDLE
    assert s.core.route_active and not s.core._obstacle_retry_pending


def test_failed_maneuver_retries_in_ten_seconds_without_classification(monkeypatch):
    s=Scenario(monkeypatch);c=s.core
    c._advice_stop_since=s.now-61.
    assert c._start_avoidance_sequence(c.route.waypoints[0],c.current_pose,.8,.9)
    c._retry_obstacle('avoidance_failed')
    start=s.now
    assert c._obstacle_retry_since==start
    s.advance(9.8)
    assert not c.avoid_active and c.take_advice_request() is None
    assert c._obstacle_display_state()['obstacle_wait_remaining_sec']==pytest.approx(.2)
    s.advance(.3)
    assert c.avoid_active and c.take_advice_request() is None


def test_failed_maneuver_clock_starts_after_wheels_stop(monkeypatch):
    s=Scenario(monkeypatch);c=s.core
    assert c._start_avoidance_sequence(c.route.waypoints[0],c.current_pose,.8,.9)
    s.advance(.1,speed=.2);c._retry_obstacle('avoidance_failed')
    assert c._obstacle_retry_since is None
    s.advance(12.,speed=.2)
    assert not c.avoid_active and c._obstacle_retry_since is None
    s.advance(2.2)
    start=c._obstacle_retry_since
    assert start is not None
    s.advance(start+9.8-s.now)
    assert not c.avoid_active
    s.advance(.3);assert c.avoid_active


def start_classified_avoidance(s):
    request = s.core.take_advice_request()
    assert request is not None
    assert s.core.submit_advice(
        AdviceDecision(action='avoid', obstacle_class='fixed', confidence=.9),
        context=request.context)
    for _ in range(610):
        s.advance(.1)
        if s.core.avoid_active:
            return
    pytest.fail('initial avoidance did not start')


@pytest.mark.parametrize('clear_during_motion', [False, True])
def test_moved_avoidance_restop_uses_ten_second_retry_without_new_classification(
        monkeypatch, clear_during_motion):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.core.update_pose(Pose(-.05, .02))
    s.advance(.5, speed=.2, blocked=not clear_during_motion)
    s.advance(2.2)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core._obstacle_retry_pending and s.core._obstacle_retry_after_avoidance
    assert not s.core.avoid_active and not s.core.avoid_subgoals
    assert s.core.take_advice_request() is None
    confirmed = s.core._obstacle_retry_since
    assert confirmed is not None
    s.advance(confirmed + 9.8 - s.now)
    assert not s.core.avoid_active and s.core.avoid_attempt_count == 1
    s.advance(.3)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.avoid_attempt_count == 2 and s.core.take_advice_request() is None


def test_moved_avoidance_hint_outage_keeps_short_retry_deadline(monkeypatch):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(.5, speed=.2)
    s.advance(2.2, hints=False)
    assert s.core._obstacle_retry_pending and s.core._obstacle_retry_after_avoidance
    confirmed = s.core._obstacle_retry_since
    s.advance(12., hints=False)
    assert not s.core.avoid_active and s.core.take_advice_request() is None
    assert s.core._obstacle_retry_since == confirmed
    s.advance(.1)
    assert s.core.avoid_active and s.core.avoid_attempt_count == 2


@pytest.mark.parametrize('hints', [False, True])
@pytest.mark.parametrize('last_goal', [False, True])
def test_local_subgoal_arrival_precedes_restop_failure_and_reclassification(
        monkeypatch, hints, last_goal):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(.5, speed=.2)
    if last_goal:
        s.core.update_pose(s.core.avoid_subgoals[0][1])
        s.advance(.1, speed=.2)
    # Stop samples may arrive before the next control tick and the arrival pose.
    for _ in range(22):
        s.now += .1
        s.core.update_wheel_odometry(0., 0.)
    if hints:
        s.core.update_hint_stat(True, .8, .9, True)
    s.core.update_pose(s.core.avoid_subgoals[0][1])
    s.core.tick()
    assert not s.core._obstacle_retry_pending
    if last_goal:
        assert s.core.status == FollowerStatus.RUNNING
        assert s.core.avoid_completed and not s.core.avoid_active
        assert not s.core.avoid_subgoals
    else:
        assert s.core.status == FollowerStatus.AVOIDING
        assert s.core.avoid_subgoals[0][0] == 'avoid_forward_L'
        assert s.core.take_advice_request() is None
        if hints:
            s.advance(.1)
            assert s.core.status == FollowerStatus.AVOIDING
            assert not s.core._obstacle_retry_pending


@pytest.mark.parametrize('move_in_second_step', [False, True])
def test_second_local_subgoal_uses_its_own_motion_and_stagnation_window(
        monkeypatch, move_in_second_step):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(.5, speed=.2)
    for _ in range(22):
        s.now += .1
        s.core.update_wheel_odometry(0., 0.)
    s.core.update_hint_stat(True, .8, .9, True)
    s.core.update_pose(s.core.avoid_subgoals[0][1])
    s.core.tick()
    assert s.core.avoid_subgoals[0][0] == 'avoid_forward_L'
    s.advance(.1)
    assert s.core.status == FollowerStatus.AVOIDING
    assert not s.core._obstacle_retry_pending
    if move_in_second_step:
        s.advance(.5, speed=.2)
        s.advance(2.2)
    else:
        s.advance(14.7)
        assert s.core.status == FollowerStatus.AVOIDING
        assert not s.core._obstacle_retry_pending
        s.advance(.5)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core._obstacle_retry_pending and s.core._obstacle_retry_after_avoidance
    assert s.core.take_advice_request() is None
    confirmed = s.core._obstacle_retry_since
    s.advance(confirmed + 9.8 - s.now)
    assert not s.core.avoid_active
    s.advance(.3)
    assert s.core.avoid_attempt_count == 2


def test_rotation_between_ticks_counts_as_motion_before_restop(monkeypatch):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    # A fresh angular-motion sample must survive a later stopped sample before tick.
    s.now += .01
    s.core.update_wheel_odometry(0., .2)
    s.now += .01
    s.core.update_wheel_odometry(0., 0.)
    s.advance(2.2)
    assert s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core._obstacle_retry_pending and s.core._obstacle_retry_after_avoidance
    assert s.core.take_advice_request() is None


def test_clear_front_during_local_stop_keeps_the_active_maneuver(monkeypatch):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(.5, speed=.2)
    s.advance(2.2, blocked=False)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.avoid_active and not s.core._obstacle_retry_pending
    assert s.core.avoid_attempt_count == 1 and s.core.take_advice_request() is None
    s.advance(.1)
    assert s.core._obstacle_retry_pending


def test_odom_gap_without_motion_does_not_trigger_the_short_failure_path(monkeypatch):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(1., odom=False)
    s.advance(2.2)
    assert s.core.status == FollowerStatus.AVOIDING
    assert s.core.avoid_active and not s.core._obstacle_retry_pending
    assert s.core.take_advice_request() is None


def test_road_blocked_confirmation_takes_priority_over_local_restop_retry(monkeypatch):
    s = Scenario(monkeypatch)
    start_classified_avoidance(s)
    s.advance(.5, speed=.2)
    s.core.update_control_inputs(road_blocked=True)
    blocked_since = s.now
    s.advance(2.2)
    confirmed = s.core._advice_stop_since
    assert s.core.status == FollowerStatus.AVOIDING
    assert not s.core._obstacle_retry_pending and s.core.take_advice_request() is None
    s.advance(blocked_since + 5.1 - s.now)
    assert s.core.status == FollowerStatus.WAITING_REROUTE
    assert s.core.last_stagnation_reason == 'road_blocked'
    assert s.core._reroute_stop_since == confirmed
    s.core.notify_reroute_failed('planner_unavailable')
    assert s.core._advice_stop_since == confirmed
    assert s.core._obstacle_retry_after_avoidance
    assert s.core._obstacle_retry_since == s.now
    s.advance(9.8)
    assert not s.core.avoid_active
    s.advance(.3)
    assert s.core.avoid_attempt_count == 2

@pytest.mark.parametrize('left,right,sign', [(.1, .05, 1), (.05, .1, -1), (.1, .1, -1), (0., 0., -1)])
def test_no_space_after_avoidance_repeats_observation_after_wait(monkeypatch, left, right, sign):
    s = Scenario(monkeypatch)
    c = s.core
    wp = c.route.waypoints[0]
    assert c._start_avoidance_sequence(wp, c.current_pose, .8, .9)
    c._retry_obstacle('avoidance_failed')
    wp.left_open, wp.right_open = left, right
    s.advance(c.avoidance_retry_wait_sec + .2)
    assert c.status == FollowerStatus.OBSERVING_SIDE
    assert c.last_target == Pose(0., 0., sign * math.pi / 4)
    for step in range(2, 10):
        c.update_pose(c.last_target)
        s.advance(.1)
        assert c.status == FollowerStatus.WAITING_OBSTACLE
        assert not c._advice_hint_fresh()
        s.advance(c.avoidance_retry_wait_sec - .1)
        assert c.status == FollowerStatus.WAITING_OBSTACLE
        s.advance(.4)
        assert c.status == FollowerStatus.OBSERVING_SIDE
        angle = sign * step * math.pi / 4
        assert math.cos(c.last_target.yaw - angle) == pytest.approx(1.)
    c.update_pose(c.last_target)
    s.advance(.5, blocked=False)
    assert c.status == FollowerStatus.RUNNING
    assert c.index == 0 and c.avoid_attempt_count == 1
