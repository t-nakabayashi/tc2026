from types import SimpleNamespace as NS
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose, PoseStamped, Twist
from tc_route_msgs.msg import Route, FollowerState
from robot_navigator.robot_navigator_node import RobotNavigator
from robot_navigator.resume_target_gate import ResumeTargetGate
from robot_navigator.target_guard_core import TargetGuard
from robot_navigator.input_watchdog_core import InputWatchdog


def harness():
    outputs = []
    node = NS(current_goal=Pose(), current_route_version=100, _road_block_active=False,
              _last_goal_stamp=None, _goal_sequence=0, integral_w=1., prev_yaw_error=1.,
              _resume_target_gate=ResumeTargetGate(), _target_guard=TargetGuard(),
              input_watchdog=InputWatchdog({'pose': 1., 'odom': 1.}),
              marker_frame='visualization_only', now=100., cmd_pub=NS(publish=outputs.append))
    node.get_clock = lambda: NS(now=lambda: NS(nanoseconds=int(node.now*1e9)))
    node._input_time_seconds = lambda: node.now
    for name in ('pose', 'odom'):
        node.input_watchdog.receive(name, node.now)
    return node, outputs


def state(node, version=101, target_stamp=11):
    msg = FollowerState(route_version=version, state='RUNNING', target_valid=True)
    msg.header.stamp.sec = int(node.now)
    msg.header.stamp.nanosec = int((node.now-int(node.now))*1e9)
    msg.target.header.stamp.sec = target_stamp
    msg.target.header.frame_id = 'map'
    msg.target.pose.orientation.w = 1.
    msg.target.pose.position.x = 4.
    return msg


def test_prepared_route_clears_old_goal_until_new_version_is_started():
    node, outputs = harness()
    route = Route(version=101, require_manual_start=True)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    assert node.current_goal is None and outputs[-1] == Twist()
    RobotNavigator.on_resume_follower(node, state(node, version=100))
    assert node.current_goal is None
    node.now += .1
    RobotNavigator.on_resume_follower(node, state(node, target_stamp=9))
    assert node.current_goal is None
    node.now += .1
    RobotNavigator.on_resume_follower(node, state(node))
    assert node.current_goal.position.x == 4.
    assert node._resume_target_gate.pending_version is None


def test_selected_start_accepts_avoidance_when_initial_running_notification_is_missing():
    node, commands = harness()
    route = Route(version=101, require_manual_start=True)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    assert node.current_goal is None and commands[-1] == Twist()
    # 開始後のRUNNINGを受信する前に待機・回避へ移った場合を再現する。
    message = state(node)
    message.state = 'WAITING_OBSTACLE'
    message.target_valid = False
    RobotNavigator.on_resume_follower(node, message)
    assert node.current_goal is None
    node.now += .1
    message = state(node)
    message.state = 'AVOIDING'
    RobotNavigator.on_resume_follower(node, message)
    assert node._target_guard.valid
    assert node.current_goal is not None
    assert node._resume_target_gate.pending_version is None


def test_new_normal_route_replaces_an_older_selected_start_hold():
    node, _ = harness()
    route = Route(version=101, require_manual_start=True)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    route = Route(version=102, require_manual_start=False)
    route.header.stamp.sec = 11
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    RobotNavigator.on_resume_follower(node, state(node, version=102, target_stamp=12))
    assert node.current_goal.position.x == 4.
    assert node._resume_target_gate.pending_version is None


def test_first_follower_state_can_arrive_before_pose_and_odom():
    node, commands = harness()
    node.input_watchdog.last_received.clear()
    route = Route(version=101)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    RobotNavigator.on_resume_follower(node, state(node))
    assert node.current_goal is None and commands[-1] == Twist()
    assert not node._target_guard.recovery_required
    assert not node._target_guard.ever_authorized
    node.now += .1
    for name in ('pose', 'odom'):
        node.input_watchdog.receive(name, node.now)
    RobotNavigator.on_resume_follower(node, state(node))
    assert node.current_goal is not None
    assert node._target_guard.valid and not node._target_guard.recovery_required


def test_start_during_input_loss_cannot_rearm_until_inputs_recover_and_start_is_repeated():
    node, commands = harness()
    route = Route(version=101)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    RobotNavigator.on_resume_follower(node, state(node))
    assert node.current_goal is not None

    node.input_watchdog.last_received.pop('pose')
    node.get_logger = lambda: NS(warn=lambda *args, **kwargs: None)
    node._stale_inputs = ()
    node.now = 100.1
    RobotNavigator.on_timer(node)
    assert node.current_goal is None
    assert node._target_guard.recovery_required

    node.now = 100.11
    RobotNavigator.on_resume_follower(node, state(node))
    node.now = 100.14
    premature_start = state(node, target_stamp=100)
    premature_start.manual_start_stamp = Time(sec=100, nanosec=120_000_000)
    premature_start.target.header.stamp.nanosec = 130_000_000
    RobotNavigator.on_resume_follower(node, premature_start)
    assert node.input_watchdog.stale_inputs(node.now) == ('pose',)
    assert node.current_goal is None
    assert commands[-1] == Twist()
    assert not node._target_guard.valid and node._target_guard.recovery_required

    # 入力が戻っても、欠落中に受理された開始操作では復旧しない。
    node.input_watchdog.receive('pose', 100.15)
    for now in (100.16, 100.17):
        node.now = now
        message = state(node, target_stamp=100)
        message.manual_start_stamp = premature_start.manual_start_stamp
        message.target.header.stamp = premature_start.target.header.stamp
        RobotNavigator.on_resume_follower(node, message)
        assert node.current_goal is None
        assert node._target_guard.recovery_required
        assert commands[-1] == Twist()

    # 入力復帰を確認した後の新しい開始と目標だけで再開する。
    node.now = 100.19
    resumed = state(node, target_stamp=100)
    resumed.manual_start_stamp = Time(sec=100, nanosec=180_000_000)
    resumed.target.header.stamp.nanosec = 185_000_000
    RobotNavigator.on_resume_follower(node, resumed)
    assert node.current_goal is not None
    assert node._target_guard.valid and not node._target_guard.recovery_required


def test_alignment_at_selected_start_can_accept_target_and_resets_on_mode_change():
    node, commands = harness()
    route = Route(version=101, require_manual_start=True)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    message = state(node)
    message.state = 'ALIGNING_STOP'
    RobotNavigator.on_resume_follower(node, message)
    assert node.current_goal is not None
    assert node._resume_target_gate.pending_version is None
    assert node._follower_control_state == 'ALIGNING_STOP'
    assert node.integral_w == node.prev_yaw_error == 0.

    # 同一stampの目標でもモード変更で旋回・位置到達の履歴を破棄する。
    node.integral_w = node.prev_yaw_error = 1.
    node._within_goal_pos_tolerance = node._within_goal_ang_tolerance = True
    node.now += .1
    RobotNavigator.on_resume_follower(node, state(node))
    assert node._follower_control_state == 'RUNNING'
    assert node.integral_w == node.prev_yaw_error == 0.
    assert not node._within_goal_pos_tolerance and not node._within_goal_ang_tolerance

    node.now += .1
    message = state(node)
    message.state = 'WAITING_STOP'
    RobotNavigator.on_resume_follower(node, message)
    assert node.current_goal is None and node._follower_control_state == ''
    assert commands[-1] == Twist()



def test_recovery_return_uses_same_low_speed_mode_as_free_points():
    node, _ = harness()
    route = Route(version=101)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    for phase in ('recovery_executing', 'recovery_local_avoiding', 'recovery_returning', 'none'):
        node.now += .1
        msg = state(node)
        msg.state = 'AVOIDING' if phase != 'none' else 'RUNNING'
        msg.obstacle_phase = phase
        RobotNavigator.on_resume_follower(node, msg)
        assert node.current_goal is not None
        assert node._recovery_motion == (phase != 'none')


def test_same_pose_and_stamp_switching_running_avoiding_resets_arrival_latches():
    node, _ = harness()
    route = Route(version=101)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    RobotNavigator.on_resume_follower(node, state(node))
    target_stamp = node._last_goal_stamp
    goal_sequence = node._goal_sequence
    for mode in ('AVOIDING', 'RUNNING'):
        node._within_goal_pos_tolerance = node._within_goal_ang_tolerance = True
        node.integral_w = node.prev_yaw_error = 1.
        node.now += .1
        message = state(node)
        message.state = mode
        RobotNavigator.on_resume_follower(node, message)
        assert node.current_goal == message.target.pose
        assert node._last_goal_stamp == target_stamp
        assert node._goal_sequence == goal_sequence
        assert node._follower_control_state == mode
        assert not node._within_goal_pos_tolerance and not node._within_goal_ang_tolerance
        assert node.integral_w == node.prev_yaw_error == 0.
        assert not node._recovery_motion


def test_recovery_local_wait_invalidates_goal_before_low_speed_retry():
    node, commands = harness()
    route = Route(version=101)
    route.header.stamp.sec = 10
    route.header.frame_id = 'map'
    RobotNavigator.on_active_route(node, route)
    msg = state(node);msg.state = 'AVOIDING';msg.obstacle_phase = 'recovery_executing'
    RobotNavigator.on_resume_follower(node, msg)
    assert node.current_goal is not None
    node.now += .1
    msg = state(node);msg.state = 'WAITING_OBSTACLE';msg.obstacle_phase = 'recovery_local_wait'
    msg.target_valid = False
    RobotNavigator.on_resume_follower(node, msg)
    assert node.current_goal is None and commands[-1] == Twist()
    for _ in range(100):
        node.now += .1
        for name in ('pose', 'odom'):
            node.input_watchdog.receive(name, node.now)
        msg = state(node);msg.state = 'WAITING_OBSTACLE';msg.obstacle_phase = 'recovery_local_wait'
        msg.target_valid = False
        RobotNavigator.on_resume_follower(node, msg)
        assert node.current_goal is None
    node.now += .1
    msg = state(node, target_stamp=int(node.now));msg.state = 'AVOIDING';msg.obstacle_phase = 'recovery_local_avoiding'
    RobotNavigator.on_resume_follower(node, msg)
    assert node.current_goal is not None and node._recovery_motion
