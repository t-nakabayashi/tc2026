"""許容幅を超える回避を生成せず、成立しない閉塞では待機を維持する。"""
import math

import pytest

from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


def prepared_core(left=1., right=1.):
    core = FollowerCore()
    waypoint = Waypoint('1', Pose(10., 0.), left_open=left, right_open=right)
    core.update_route(Route(1, [waypoint]))
    core.update_pose(Pose(2., 3., .7))
    core.tick()
    return core, waypoint


def _assert_no_plan(core) -> None:
    assert not core.avoid_subgoals
    assert not core.avoid_active
    assert core.avoid_plan_sequence == 0


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('invalid', [0., -.1, .1, math.nextafter(.35, 0.),
                                    float('nan'), float('inf'), -float('inf')])
def test_unavailable_or_too_small_waypoint_width_never_gets_minimum_width(side, invalid):
    """許容幅が最小オフセットに満たない側は、必要量が小さくても回避しない."""
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side], hints[side] = invalid, .1
    core, waypoint = prepared_core(**widths)
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, hints['left'], hints['right'])
    _assert_no_plan(core)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('invalid', [0., -.1, float('nan'), float('inf'), -float('inf')])
def test_side_without_a_valid_required_shift_is_unavailable(side, invalid):
    """必要量が得られない（0・負・非有限）側は回避しない."""
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side], hints[side] = 1., invalid
    core, waypoint = prepared_core(**widths)
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, hints['left'], hints['right'])
    _assert_no_plan(core)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('waypoint_limit,required,global_limit,expected', [
    (.6, .8, 5., .6), (2., 3., .7, .7), (.5, math.nextafter(.5, 1.), 5., .5),
])
def test_required_shift_beyond_every_limit_falls_back_to_truncated_avoidance(
        side, waypoint_limit, required, global_limit, expected):
    """どちらの側も必要量が上限を超える場合、上限まで切り詰めた回避を試みる.

    許容幅内の回避を優先し、再経路要求へは移らない。
    """
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side], hints[side] = waypoint_limit, required
    core, waypoint = prepared_core(**widths)
    core.avoid_max_offset_m = global_limit
    assert core._start_avoidance_sequence(waypoint, core.current_pose, hints['left'], hints['right'])
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == expected


@pytest.mark.parametrize('left,right,hint_left,hint_right,side,offset', [
    # 右は必要量が上限内、左は不足。不足の小さい左より、成立する右を優先する。
    (1., .9, 1.05, .9, 'right', .9),
    # 両側とも不足。不足の小さい側を上限で試みる。
    (.6, .8, 1., .9, 'right', .8),
    (.8, .6, .9, 1., 'left', .8),
    # 上限が最小オフセットに満たない側は切り詰めの候補にもしない。
    (.3, .6, .4, 2., 'right', .6),
])
def test_feasible_side_is_preferred_over_truncated_avoidance(left, right, hint_left,
                                                            hint_right, side, offset):
    core, waypoint = prepared_core(left, right)
    assert core._start_avoidance_sequence(waypoint, core.current_pose, hint_left, hint_right)
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == pytest.approx(offset)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('waypoint_limit,required,global_limit,expected', [
    (.6, .5, 5., .5), (1., .1, 5., .35), (2., .7, .7, .7), (.35, .35, .35, .35),
    (.5, .5, 5., .5),
])
def test_lateral_component_is_required_shift_raised_to_minimum(side, waypoint_limit, required,
                                                               global_limit, expected):
    """横移動量は必要量と最小オフセットの大きい方で、各上限以内に収まる."""
    widths = {'left': 0., 'right': 0.}
    hints = {'left': 0., 'right': 0.}
    widths[side], hints[side] = waypoint_limit, required
    core, waypoint = prepared_core(**widths)
    core.avoid_max_offset_m = global_limit
    origin = core.current_pose
    assert core._start_avoidance_sequence(waypoint, origin, hints['left'], hints['right'])
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == expected
    assert required <= core.avoid_selected_offset_m <= min(waypoint_limit, global_limit)
    sign = 1. if side == 'left' else -1.
    for _, goal in core.avoid_subgoals:
        lateral = -math.sin(origin.yaw)*(goal.x-origin.x) + math.cos(origin.yaw)*(goal.y-origin.y)
        assert lateral == pytest.approx(sign*expected)


@pytest.mark.parametrize('left,right,hint_left,hint_right,side,offset', [
    (.1, .8, 1., .5, 'right', .5),
    (.8, .1, .5, 1., 'left', .5),
    (float('nan'), .8, 1., .5, 'right', .5),
    (.8, float('inf'), .5, 1., 'left', .5),
    (.8, .8, float('nan'), .5, 'right', .5),
    (.8, .8, .5, float('inf'), 'left', .5),
    (.8, .8, .6, .5, 'right', .5),
    (.8, .8, .5, .5, 'left', .5),
    # 右前方の単独コーン: 左は小さな移動で足り、右は大きく回り込む必要がある。
    (1.5, 1.5, .16, .78, 'left', .35),
    (1., 1., .7, .2, 'right', .35),
])
def test_selects_only_feasible_side_with_smaller_offset(left, right, hint_left, hint_right, side, offset):
    core, waypoint = prepared_core(left, right)
    assert core._start_avoidance_sequence(waypoint, core.current_pose, hint_left, hint_right)
    assert core.avoid_selected_side == side
    assert core.avoid_selected_offset_m == offset


@pytest.mark.parametrize('left,right', [(0., 0.), (.1, .2), (-1., -1.),
                                       (float('nan'), float('inf'))])
def test_blocked_without_a_feasible_side_keeps_waiting_without_reroute(monkeypatch, left, right):
    """回避の候補が無い場合、再経路を要求せず現在の目標のまま待機を続ける.

    障害物が動けば現在の目標への追従を再開できるため、経路を保持する。
    """
    core, waypoint = prepared_core(left, right)
    core.stagnation_grace_until = 0.
    monkeypatch.setattr(core, '_check_stagnation_tick', lambda **_: True)
    core.update_hint_stat(True, 1., 1., True)
    output = core.tick()
    assert output.state['status'] == 'WAITING_OBSTACLE'
    assert core.route_active
    assert core.last_stagnation_reason == 'no_space'
    assert output.target_pose == waypoint.pose
    assert not core.avoid_active and not core.avoid_subgoals
    assert core.avoid_plan_sequence == 0
    # 候補不足も10秒の再試行待機に入り、毎周期の候補生成を繰り返さない。
    assert core._obstacle_retry_pending
    assert core.tick().state['status'] == 'WAITING_OBSTACLE'
    assert core.avoid_plan_sequence == 0


def test_unblocked_hint_does_not_create_an_avoidance_or_force_rerouting(monkeypatch):
    core, _ = prepared_core(0., 0.)
    core.stagnation_grace_until = 0.
    monkeypatch.setattr(core, '_check_stagnation_tick', lambda **_: True)
    core.update_hint_stat(False, 0., 0., True)
    assert core.tick().state['status'] == FollowerStatus.RUNNING.name
    assert not core.avoid_active


@pytest.mark.parametrize('parameter', ['avoid_min_offset_m', 'avoid_max_offset_m',
                                     'avoid_forward_clearance_m', 'avoid_back_offset_m'])
@pytest.mark.parametrize('invalid', [-1., float('nan'), float('inf'), -float('inf')])
def test_invalid_geometry_settings_cannot_create_a_plan(parameter, invalid):
    core, waypoint = prepared_core()
    setattr(core, parameter, invalid)
    with pytest.raises(ValueError, match=parameter):
        core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
    assert not core.avoid_subgoals


def test_minimum_cannot_exceed_maximum_and_zero_width_disables_avoidance():
    core, waypoint = prepared_core()
    core.avoid_max_offset_m = .1
    with pytest.raises(ValueError, match='avoid_min_offset_m'):
        core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
    core.avoid_min_offset_m = core.avoid_max_offset_m = 0.
    core.validate_avoidance_parameters()
    assert not core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)


def test_zero_forward_clearance_is_rejected_but_zero_back_offset_is_valid():
    core, waypoint = prepared_core()
    core.avoid_forward_clearance_m = 0.
    with pytest.raises(ValueError, match='avoid_forward_clearance_m'):
        core.validate_avoidance_parameters()
    core.avoid_forward_clearance_m = 2.
    core.avoid_back_offset_m = 0.
    core.validate_avoidance_parameters()
    assert core._start_avoidance_sequence(waypoint, core.current_pose, 1., 1.)
