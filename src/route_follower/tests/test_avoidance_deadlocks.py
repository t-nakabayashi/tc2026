"""回避の進捗停止と候補探索の行き詰まりを再現する。"""

import math

import pytest

from route_follower.follower_core import FollowerStatus, Pose
from test_obstacle_retry import Scenario
from test_stop_avoidance_boundary import setup_stop


def test_failed_plan_tries_other_side_and_offsets_before_repeating(monkeypatch):
    s = Scenario(monkeypatch, ai=False)
    core = s.core
    plans = []
    for _ in range(6):
        assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, .8, .9)
        plans.append((core.avoid_selected_side, core.avoid_selected_offset_m))
        core._retry_obstacle('avoidance_failed')
    assert plans[0] == ('left', .8)
    assert plans[1] == ('right', .9)
    assert len(set(plans)) == 6


@pytest.mark.parametrize('speed,angular', [(0., .11), (.06, 0.)])
def test_wheel_motion_without_pose_progress_releases_local_goal(monkeypatch, speed, angular):
    s = Scenario(monkeypatch, ai=False)
    core = s.core
    assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, .8, .9)
    core.status = FollowerStatus.AVOIDING
    for _ in range(400):
        s.now += .1
        core.update_pose(Pose(0., 0.))
        core.update_wheel_odometry(speed, angular)
        core.update_hint_stat(True, .8, .9, True)
        core.tick()
        if core.status != FollowerStatus.AVOIDING:
            break
    assert core.status == FollowerStatus.WAITING_OBSTACLE
    assert core.last_stagnation_reason == 'avoidance_no_progress'
    assert not core.avoid_active
    assert core.route_active
    # 失敗検出後も停止確認から10秒を数え、別候補へ進む。
    s.advance(2.2)
    confirmed = core._obstacle_retry_since
    assert confirmed is not None
    s.advance(confirmed + 9.9 - s.now)
    assert core.status == FollowerStatus.WAITING_OBSTACLE
    s.advance(.2)
    assert core.status == FollowerStatus.AVOIDING
    assert core.avoid_selected_side == 'right'


@pytest.mark.parametrize('right_need', [1.2, .9])
def test_stop_rejection_does_not_hide_other_truncated_side(right_need):
    core = setup_stop(distance=.8)
    core.current_pose = Pose(0., 0., math.pi / 2.)
    wp = core.get_current_waypoint()
    wp.left_open, wp.right_open = 1., 1.
    # 右は停止境界を越える。左は最大1mの範囲で候補が成立する。
    assert core._start_avoidance_sequence(wp, core.current_pose, 1.3, right_need)
    assert core.avoid_selected_side == 'left'
    assert all(p.x <= .7 for _, p in core.avoid_subgoals)


def test_actual_progress_keeps_local_goal_and_new_goal_has_its_own_deadline(monkeypatch):
    s = Scenario(monkeypatch, ai=False)
    core = s.core
    assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, .8, .9)
    core.status = FollowerStatus.AVOIDING
    goal = core.last_target
    distance = math.hypot(goal.x, goal.y)
    for step in range(1, 401):
        s.now += .1
        traveled = step * .001
        core.update_pose(Pose(goal.x * traveled / distance, goal.y * traveled / distance))
        core.update_wheel_odometry(.06, 0.)
        core.update_hint_stat(True, .8, .9, True)
        core.tick()
        assert core.status == FollowerStatus.AVOIDING
        assert core.last_target == goal
    # 横移動を終えた直後の前進目標には、新しく15秒の監視窓を用いる。
    core.update_pose(goal)
    core.tick()
    assert core.last_target != goal
    s.now += .1
    core.update_pose(goal)
    core.update_wheel_odometry(.06, 0.)
    core.update_hint_stat(True, .8, .9, True)
    core.tick()
    assert core.status == FollowerStatus.AVOIDING


def test_candidate_search_rechecks_live_width_and_has_no_attempt_limit(monkeypatch):
    s = Scenario(monkeypatch, ai=False)
    core = s.core
    for attempt in range(100):
        assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, .8, .9)
        core._retry_obstacle('avoidance_failed')
    assert core.avoid_attempt_count == 100
    assert len(core._avoid_candidate_history) <= 32
    core.route.waypoints[0].right_open = 0.
    for _ in range(10):
        assert core._start_avoidance_sequence(core.get_current_waypoint(), core.current_pose, .8, .9)
        assert core.avoid_selected_side == 'left'
        core._retry_obstacle('avoidance_failed')


@pytest.mark.parametrize('timeout', [0., -1., math.inf, math.nan, 'invalid'])
def test_progress_timeout_requires_positive_finite_configuration(monkeypatch, timeout):
    s = Scenario(monkeypatch, ai=False)
    s.core.avoidance_progress_timeout_sec = timeout
    with pytest.raises(ValueError, match='avoidance_progress_timeout_sec'):
        s.core.validate_avoidance_parameters()
