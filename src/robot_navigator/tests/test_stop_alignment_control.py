"""停止点方位合わせの速度契約をROSノードを起動せず検証する。"""

import math
from types import SimpleNamespace as NS

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, Twist

from robot_navigator.input_watchdog_core import InputWatchdog
from robot_navigator.robot_navigator_node import RobotNavigator
from robot_navigator.target_guard_core import TargetGuard


def pose(x=0.0, y=0.0, yaw=0.0):
    value = Pose()
    value.position.x, value.position.y = float(x), float(y)
    value.orientation.z = math.sin(yaw / 2.0)
    value.orientation.w = math.cos(yaw / 2.0)
    return value


def controller():
    return NS(
        _follower_control_state='ALIGNING_STOP',
        stop_alignment_yaw_tolerance_rad=.10,
        stop_alignment_linear_speed_tolerance_mps=.03,
        prev_cmd_vel=Twist(), max_v=1., max_w=1., max_a_v=.7, max_a_w=.6,
        max_decel_v=1.5, braking_delay_sec=.2, dt=.05, pos_tol=.5, ang_tol=.25,
        _within_goal_pos_tolerance=False, _within_goal_ang_tolerance=False,
        integral_w=0., integral_w_limit=1000., prev_yaw_error=0.,
        kp_w=.65, ki_w=.001, kd_w=.02,
        obstacle_distance=None, min_obstacle_distance=.5,
        quaternion_to_yaw=RobotNavigator.quaternion_to_yaw,
        normalize_angle=RobotNavigator.normalize_angle,
    )


@pytest.mark.parametrize('anchor_xy', [(0., 0.), (.577, 0.), (-2., 4.)])
@pytest.mark.parametrize('state', ['ALIGNING_STOP', 'OBSERVING_SIDE'])
def test_alignment_uses_yaw_and_never_translates_toward_drifted_anchor(anchor_xy, state):
    node = controller()
    node._follower_control_state = state
    current = pose(yaw=math.radians(28.))
    target = pose(*anchor_xy, yaw=math.radians(3.))
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, current, Twist(), target)
    assert command.linear.x == 0.
    assert -node.max_w <= command.angular.z < 0.
    assert debug['angle_diff'] == pytest.approx(math.radians(25.))
    assert debug['aligning_stop'] and not debug['target_reached']


@pytest.mark.parametrize('residual_speed', [.8, -.2, math.nan, math.inf])
def test_alignment_brakes_measured_translation_before_rotating(residual_speed):
    node = controller()
    velocity = Twist()
    velocity.linear.x = residual_speed
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), velocity, pose(yaw=math.pi))
    assert command == Twist()
    assert debug['alignment_braking']
    assert node.integral_w == node.prev_yaw_error == 0.
    velocity.linear.x = 0.
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), velocity, pose(yaw=math.pi))
    assert command.linear.x == 0.
    assert 0. < abs(command.angular.z) <= node.max_w
    assert not debug['alignment_braking']


def test_alignment_ignores_normal_angle_latch_and_does_not_stop_at_quarter_radian():
    node = controller()
    node._within_goal_ang_tolerance = True
    node.obstacle_distance = .3
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), Twist(), pose(yaw=.15))
    assert command.linear.x == 0.
    assert command.angular.z > 0.
    assert not debug['target_reached']


def test_alignment_rechecks_yaw_until_follower_finishes_the_stop():
    node = controller()
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), Twist(), pose(yaw=.09))
    assert command == Twist() and debug['target_reached']
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), Twist(), pose(yaw=.16))
    assert command.linear.x == 0. and command.angular.z > 0.
    assert not debug['target_reached']


def timer_controller():
    """通信を作らずcallbackと周期処理を呼び、実際の出力を観測する。"""
    node = controller()
    node.commands, node.statuses = [], []
    node.now = 100.
    node.current_pose, node.current_goal, node.current_velocity = pose(), pose(yaw=.4), Twist()
    node.input_watchdog = InputWatchdog({'pose': 1., 'odom': 1.})
    node._target_guard = TargetGuard(timeout=.2)
    node._target_guard.route(1, 99.)
    assert node._target_guard.receive(
        version=1, state='ALIGNING_STOP', issued=100., now=100., ros_now=100.,
        target_valid=True, target_stamp=99.5)
    for name in ('pose', 'odom'):
        node.input_watchdog.receive(name, node.now)
    node._stale_inputs = ()
    node._input_time_seconds = lambda: node.now
    node.get_clock = lambda: NS(now=lambda: NS(
        nanoseconds=int(node.now * 1e9), to_msg=lambda: Time(sec=int(node.now))))
    node.get_logger = lambda: NS(warn=lambda *args, **kwargs: None, info=lambda *args: None)
    node.cmd_pub = NS(publish=node.commands.append)
    node.control_status_pub = NS(publish=node.statuses.append)
    node._should_stop_due_to_road_block = lambda: False
    node.compute_time_optimal_cmd_vel = lambda **kwargs: (
        RobotNavigator.compute_time_optimal_cmd_vel(node, **kwargs))
    node.publish_direction_marker = lambda *args: None
    node._log_fp = None
    return node


def test_timer_reports_alignment_braking_and_follower_timeout_revokes_rotation():
    node = timer_controller()
    node.current_velocity.linear.x = .4
    RobotNavigator.on_timer(node)
    assert node.commands[-1] == Twist()
    assert node.statuses[-1].state == 'aligning_stop'
    assert node.statuses[-1].reason == 'braking'
    node.current_velocity.linear.x = 0.
    RobotNavigator.on_timer(node)
    assert node.commands[-1].linear.x == 0. and node.commands[-1].angular.z > 0.
    assert node.statuses[-1].state == 'aligning_stop'

    node.now = 100.21
    RobotNavigator.on_timer(node)
    assert node.commands[-1] == Twist() and node.current_goal is None
    assert node._follower_control_state == ''
    assert node._target_guard.recovery_required
    assert node.statuses[-1].reason == 'follower_timeout'


@pytest.mark.parametrize('yaw', [0., .05, .11, 1., -1.])
def test_last_resort_moves_slowly_only_after_aligning_to_verified_segment(yaw):
    node = controller()
    node._follower_control_state = 'AVOIDING'
    node._recovery_motion = True
    velocity = Twist();velocity.linear.x = .4
    cmd, _ = RobotNavigator.compute_time_optimal_cmd_vel(node,pose(yaw=yaw),velocity,pose(3,0))
    assert abs(cmd.angular.z) <= .3
    assert 0 <= cmd.linear.x <= .2
    if abs(yaw) > .1:
        assert cmd.linear.x == 0.


@pytest.mark.parametrize('yaw', [-.249, -.15, -.1001, .1001, .15, .249])
@pytest.mark.parametrize('obstacle_distance', [.4, 1.0])
def test_recovery_keeps_turning_until_translation_heading_tolerance(yaw, obstacle_distance):
    node = controller()
    node._follower_control_state = 'AVOIDING'
    node._recovery_motion = True
    node.obstacle_distance = obstacle_distance
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(yaw=yaw), Twist(), pose(3, 0))
    assert command.linear.x == 0.
    assert command.angular.z * yaw < 0.
    assert not debug['obstacle_stop']


def test_aligned_recovery_still_reports_obstacle_stop():
    node = controller()
    node._follower_control_state = 'AVOIDING'
    node._recovery_motion = True
    node.obstacle_distance = .4
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(yaw=.09), Twist(), pose(3, 0))
    assert command == Twist()
    assert debug['obstacle_stop']


@pytest.mark.parametrize('recovery', [False, True])
@pytest.mark.parametrize('distance', [.21, .3, .49])
def test_avoidance_reaches_inside_follower_quarter_metre_radius(distance, recovery):
    node = controller()
    node._follower_control_state = 'AVOIDING'
    node._recovery_motion = recovery
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), Twist(), pose(distance, 0.))
    assert command.linear.x > 0.
    assert not node._within_goal_pos_tolerance
    assert not debug['target_reached']


def test_normal_avoidance_precision_does_not_enable_recovery_speed_limits():
    node = controller()
    node._follower_control_state = 'AVOIDING'
    node._recovery_motion = False
    velocity = Twist(); velocity.linear.x = .4
    command, _ = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(yaw=.15), velocity, pose(3., 0.))
    assert command.linear.x > .2


def test_normal_navigation_keeps_configured_half_metre_tolerance():
    node = controller()
    node._follower_control_state = 'RUNNING'
    command, debug = RobotNavigator.compute_time_optimal_cmd_vel(
        node, pose(), Twist(), pose(.3, 0.))
    assert command == Twist()
    assert debug['target_reached']
