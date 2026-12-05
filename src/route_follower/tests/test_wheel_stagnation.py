"""車輪停止と自己位置の揺れを分離し、回避開始と受信断の境界を検証する。"""
import math
from types import SimpleNamespace as NS

import pytest

from route_follower import follower_core as module
from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint


@pytest.fixture
def clock(monkeypatch):
    clock = NS(now=100.)
    monkeypatch.setattr(module, 'time', NS(time=lambda: clock.now))
    return clock


def running_core():
    core = FollowerCore(NS(info=lambda *args: None))
    core.update_route(Route(1, [Waypoint('target', Pose(10., 0.), left_open=1., right_open=1.)]))
    core.update_pose(Pose(0., 0.))
    core.tick()
    return core


def step(core, clock, t, speed=0., angular=0., blocked=True, odom=True):
    clock.now = 100. + t
    if odom:
        core.update_wheel_odometry(speed, angular)
    # ICPが2秒間で10cm以上揺れても、車輪停止は継続している。
    core.update_pose(Pose(.3*math.sin(t*2), .1*math.cos(t)))
    core.update_hint_stat(blocked, 1., 1., True)
    return core.tick()


def test_localization_jitter_cannot_reset_wheel_stop_and_avoidance(clock):
    core = running_core()
    for n in range(220):
        step(core, clock, n/10)
        assert not core.avoid_active
    result = step(core, clock, 22.)
    assert result.state['status'] == 'AVOIDING'
    assert result.state['avoid_count'] == 1
    assert abs(core.last_applied_offset_m) == 1.


@pytest.mark.parametrize('speed,angular', [(.05, 0.), (-.05, 0.), (0., .1), (0., -.1)])
def test_translation_or_rotation_at_threshold_prevents_stagnation(clock, speed, angular):
    core = running_core()
    for n in range(210):
        step(core, clock, n/10, speed, angular)
    assert core.status.name == 'RUNNING'
    assert core.stagnation_hold_start is None


@pytest.mark.parametrize('source', ['missing', 'lost', 'nan', 'inf'])
def test_missing_stale_or_invalid_odometry_never_proves_stop(clock, source):
    core = running_core()
    for n in range(210):
        t = n/10
        speed = float(source) if source in ('nan', 'inf') and t >= 10. else 0.
        step(core, clock, t, speed=speed, odom=source != 'missing' and (source != 'lost' or t < 10.))
    assert core.status.name in ('RUNNING', 'WAITING_OBSTACLE')
    assert not core.avoid_active
    assert core.stagnation_hold_start is None


def test_receive_gap_between_ticks_and_motion_sample_reset_entire_stop_window(clock):
    core = running_core()
    for n in range(151):
        step(core, clock, n/10)
    # tick前に来た動作サンプルも、直後の停止サンプルで隠されない。
    clock.now += .05
    core.update_wheel_odometry(.2, 0.)
    step(core, clock, 15.1)
    assert core.stagnation_hold_start is None
    for n in range(152,181):
        step(core, clock, n/10)
    assert core._is_currently_stopped()
    # 最後の受信から0.5秒超の空白があれば、次の受信時に窓全体を数え直す。
    step(core, clock, 18.6)
    assert not core._is_currently_stopped()
    assert core.stagnation_hold_start is None


def test_front_clearance_resets_hold_and_requires_sustained_blockage(clock):
    core = running_core()
    for n in range(150):
        step(core, clock, n/10)
    step(core, clock, 15., blocked=False)
    assert core.stagnation_hold_start is None
    assert core._advice_stop_since is None
    for n in range(151,351):
        step(core, clock, n/10)
        assert not core.avoid_active
    assert step(core, clock, 35.1).state['status'] == 'AVOIDING'


@pytest.mark.parametrize('line_stop,expected', [(True, 'WAITING_STOP'), (False, 'FINISHED')])
def test_arrived_stop_or_final_point_does_not_avoid(clock, line_stop, expected):
    core = FollowerCore(NS(info=lambda *args: None))
    core.update_route(Route(1, [Waypoint('goal', Pose(0., 0.), line_stop=line_stop, left_open=1.)]))
    core.update_pose(Pose(0., 0.))
    core.tick()
    for n in range(210):
        step(core, clock, n/10)
    assert core.status.name == expected
    assert core.avoid_attempt_count == 0


def test_new_route_clears_stop_hold(clock):
    core = running_core()
    for n in range(150):
        step(core, clock, n/10)
    assert core._advice_stop_since is not None
    core.update_route(Route(2, [Waypoint('new', Pose(20., 0.), left_open=1.)]))
    step(core, clock, 15.)
    assert core.stagnation_hold_start is None
    assert core.avoid_attempt_count == 0


def test_sustained_road_block_keeps_priority_without_front_hint(clock):
    core = running_core()
    core.update_control_inputs(road_blocked=True)
    for n in range(210):
        step(core, clock, n/10, blocked=False)
    assert core.status.name == 'WAITING_REROUTE'
    assert core.last_stagnation_reason == 'road_blocked'


@pytest.mark.parametrize('state', [FollowerStatus.STAGNATION_DETECTED, FollowerStatus.WAITING_OBSTACLE])
def test_pending_advice_or_wait_cannot_start_avoidance_with_stale_odometry(clock, state):
    core = running_core()
    for n in range(40):
        step(core, clock, n/10)
    core.status = state
    core.obstacle_wait_until = clock.now - 1.
    step(core, clock, 5., odom=False)
    assert core.status.name in ('RUNNING', 'WAITING_OBSTACLE')
    assert core.avoid_attempt_count == 0


@pytest.mark.parametrize('age', [0., .5, .500001, -1., 2.])
def test_ros_odometry_callback_checks_header_age_and_planar_speed(age):
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from route_follower.route_follower_node import RouteFollowerNode
    received = []
    node = NS(get_clock=lambda: NS(now=lambda: Time(seconds=100.)),
              core=NS(wheel_odom_timeout_sec=.5, update_wheel_odometry=lambda *v: received.append(v)))
    msg = Odometry()
    msg.header.stamp = Time(seconds=100.-age).to_msg()
    msg.twist.twist.linear.x = -.03
    msg.twist.twist.linear.y = .04
    msg.twist.twist.angular.z = -.1
    RouteFollowerNode._on_wheel_odom(node, msg)
    if 0 <= age <= .5:
        assert received[0] == pytest.approx((.05, -.1))
    else:
        assert all(math.isnan(v) for v in received[0])
