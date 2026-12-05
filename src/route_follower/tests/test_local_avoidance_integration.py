"""通常回避の到達半径と停止後の再試行を、実Core・callback・制御器で結合確認する。

ROS通信は起動しない。車体は指令を積分する理想運動学で、実車の慣性や
障害物の形状・旋回空間・必要横移動量の達成を保証する試験ではない。
"""

import math
from types import SimpleNamespace as NS

import pytest

from test_stop_heading_integration import OfflineStopStack, Pose
from tc_route_msgs.msg import Route as RouteMsg
from robot_navigator.robot_navigator_node import RobotNavigator
from route_follower.follower_core import Route, Waypoint


def local_stack(monkeypatch):
    stack = OfflineStopStack(distance=1., initial_yaw_deg=0., stop_yaw_deg=0.,
                             signal_stop=False, monkeypatch=monkeypatch)
    waypoint = stack.core.route.waypoints[0]
    waypoint.pose = Pose(10., 0.)
    waypoint.line_stop = False
    waypoint.left_open = waypoint.right_open = 1.
    stack.core.last_target = waypoint.pose
    assert not stack.core.recovery_enabled
    stack.follower._voice_session = 'local-avoidance-test'
    stack.follower.pub_avoidance = NS(publish=lambda message: None)
    assert stack.core._start_avoidance_sequence(waypoint, stack.pose, .16, .78)
    stack.core.status = type(stack.core.status).AVOIDING
    return stack


def advance(stack, *, blocked=False):
    stack.core.update_hint_stat(blocked, .16, .78, True)
    speed = stack.commands[-1].linear.x if stack.commands else 0.
    return stack.step(measured_speed=speed)


def test_local_arrival_radius_is_independent_of_route_waypoint_radius(monkeypatch):
    stack = local_stack(monkeypatch)
    stack.core.arrival_threshold = .1
    _, shift = stack.core.avoid_subgoals[0]
    stack.pose = Pose(shift.x - .24, shift.y)
    advance(stack)
    assert stack.core.avoid_subgoals[0][0] == 'avoid_forward_L'
    assert stack.core.arrival_threshold == .1


@pytest.mark.parametrize('partial_distance', [.02, .30])
def test_local_shift_requires_quarter_metre_arrival_then_controller_advances(
        monkeypatch, partial_distance):
    stack = local_stack(monkeypatch)
    label, shift = stack.core.avoid_subgoals[0]
    distance = math.hypot(shift.x, shift.y)
    stack.pose = Pose(shift.x * partial_distance / distance,
                      shift.y * partial_distance / distance,
                      math.atan2(shift.y, shift.x))
    advance(stack)
    assert stack.core.avoid_subgoals[0][0] == label
    assert not stack.navigator._within_goal_pos_tolerance
    assert not stack.navigator._recovery_motion

    switched_distance = None
    for _ in range(1200):
        before = stack.pose
        advance(stack)
        if stack.core.avoid_subgoals[0][0] != label:
            switched_distance = math.hypot(before.x - shift.x, before.y - shift.y)
            break
    assert switched_distance is not None, 'navigator must reach the follower arrival radius'
    assert switched_distance < .25
    assert stack.core.avoid_subgoals[0][0] == 'avoid_forward_L'

    for _ in range(1200):
        advance(stack)
        if not stack.core.avoid_active:
            break
    assert not stack.core.avoid_active and stack.core.avoid_completed
    assert stack.core.status.name == 'RUNNING'
    assert not stack.navigator._within_goal_pos_tolerance


def test_blocked_precise_local_goal_remains_retriable(monkeypatch):
    stack = local_stack(monkeypatch)
    stack.navigator.obstacle_distance = .3
    sequence = stack.core.avoid_plan_sequence
    for _ in range(1200):
        advance(stack, blocked=True)
        if stack.core._obstacle_retry_pending:
            break
    assert stack.core._obstacle_retry_pending
    assert stack.core.status.name == 'WAITING_OBSTACLE'
    assert not stack.core.avoid_active and not stack.core.avoid_subgoals
    assert not stack.states[-1].target_valid
    retry_since = stack.core._obstacle_retry_since
    assert retry_since is not None

    while stack.seconds < retry_since + stack.core.avoidance_retry_wait_sec - stack.dt:
        advance(stack, blocked=True)
        assert not stack.core.avoid_active
    stack.navigator.obstacle_distance = None
    for _ in range(20):
        advance(stack, blocked=True)
        if stack.core.avoid_active:
            break
    assert stack.core.status.name == 'AVOIDING'
    assert stack.core.avoid_active and not stack.core._obstacle_retry_pending
    assert stack.core.avoid_plan_sequence == sequence + 1
    assert stack.states[-1].target_valid
    assert not stack.navigator._recovery_motion


def test_no_progress_stops_then_different_candidate_returns_to_route(monkeypatch):
    stack = local_stack(monkeypatch)
    stack.core.avoidance_progress_timeout_sec = 3.
    first = (stack.core.avoid_selected_side, stack.core.avoid_selected_offset_m)
    # 指令と車輪速度は出ているが自己位置が変化しない状態。
    for _ in range(160):
        frozen = stack.pose
        stack.core.update_hint_stat(True, .16, .78, True)
        command = stack.step(measured_speed=.06)
        stack.pose = frozen
        if stack.core._obstacle_retry_pending:
            break
    assert stack.core.last_stagnation_reason == 'avoidance_no_progress'
    assert stack.core.status.name == 'WAITING_OBSTACLE'
    assert command.linear.x == command.angular.z == 0.
    assert not stack.states[-1].target_valid

    # 停止確認と10秒待機を経て、別の横移動量の候補へ移る。
    for _ in range(400):
        advance(stack, blocked=True)
        if stack.core.avoid_active:
            break
    assert stack.core.avoid_active
    assert (stack.core.avoid_selected_side, stack.core.avoid_selected_offset_m) != first
    stack.core.avoidance_progress_timeout_sec = 15.
    for _ in range(1200):
        advance(stack)
        if stack.core.avoid_completed:
            break
    assert stack.core.avoid_completed and not stack.core.avoid_active
    assert stack.core.status.name == 'RUNNING'
    assert stack.states[-1].target_valid
    assert not stack.navigator._target_guard.recovery_required


def test_replacement_route_during_avoidance_drives_through_to_finish(monkeypatch):
    stack = local_stack(monkeypatch)
    advance(stack)
    assert stack.states[-1].state == 'AVOIDING'
    stack.core.update_route(Route(8, [
        Waypoint('replacement', Pose(1., 0.)),
        Waypoint('finish', Pose(3., 0.)),
    ]))
    route = RouteMsg(version=8)
    route.header.frame_id = 'map'
    route.header.stamp = stack.navigator.get_clock().now().to_msg()
    RobotNavigator.on_active_route(stack.navigator, route)

    visited = set()
    for _ in range(1200):
        command = advance(stack)
        visited.add(stack.core.index)
        if stack.core.status.name == 'FINISHED':
            break

    assert stack.core.status.name == 'FINISHED'
    assert visited == {0, 1}
    assert math.hypot(stack.pose.x - 3., stack.pose.y) < stack.core.arrival_threshold
    assert stack.states[-1].route_version == 8
    assert not stack.states[-1].target_valid
    assert command.linear.x == command.angular.z == 0.
