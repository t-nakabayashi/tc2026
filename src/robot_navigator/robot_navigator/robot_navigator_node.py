
# -*- coding: utf-8 -*-
"""
robot_navigator_node.py

ROS2 (rclpy) 実装。ROS1 の navigator.py（TimeOptimalController）を踏襲しつつ、
パッケージ/ノード名 robot_navigator に準拠したノード本体の完全実装。

- Google Python Style Guide に沿った docstring / 型ヒントを付与
- Python 3 準拠
- 日本語コメントを簡潔に付与（初見でも理解しやすい粒度）
- 旧実装の制御ロジックと各種パラメータ値を踏襲
- LaserScan や各種トピック名は既定の相対名を用い、launch の remap で変更可能
"""

from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from tc_diagnostics import DiagnosticReporter, report_alive
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration

from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Pose, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tc_route_msgs.msg import ObstacleAvoidanceHint, Route, MotionLimits, NavigationStatus, FollowerState
from visualization_msgs.msg import Marker

from robot_navigator.input_watchdog_core import InputWatchdog
from robot_navigator.braking import limit_for_stop, validate_limits, driver_compatible
from robot_navigator.resume_target_gate import ResumeTargetGate
from robot_navigator.target_guard_core import TargetGuard


@dataclass
class DebugInfo:
    """デバッグ用の情報レコード。CSV へ出力する内容を保持する。"""

    timestamp: float
    v_current: float
    w_current: float
    v_desired: float
    w_desired: float
    distance_error: float
    angle_diff: float
    angle_scaling: float
    v_desired_scaled: float
    obstacle_distance: Optional[float]


class RobotNavigator(Node):
    """robot_navigator ノード本体（ROS2版）。

    旧 ROS1 実装（TimeOptimalController）のロジック（角度誤差で線速度抑制、
    前方障害での減速/停止、PID による角速度生成など）を踏襲した。
    """

    def __init__(self) -> None:
        """ノードの初期化と通信・タイマー準備を行う。"""
        super().__init__('robot_navigator')

        # --- パラメータ宣言（i-Cartの通常加速と制動を分離） ---
        immutable = ParameterDescriptor(read_only=True)
        self.declare_parameter('max_vel', 1.0, immutable)
        self.declare_parameter('max_w', 1.0, immutable)
        self.declare_parameter('max_acc_v', 0.7, immutable)
        self.declare_parameter('max_acc_w', 0.6, immutable)
        self.declare_parameter('max_decel_v', 1.5, immutable)
        self.declare_parameter('braking_delay_sec', 0.2, immutable)
        self.declare_parameter('require_motion_limits', True, immutable)
        self.declare_parameter('pos_tol', 0.5)
        self.declare_parameter('pos_tol_exit_margin', 0.2)
        self.declare_parameter('ang_tol', 0.25)
        self.declare_parameter('stop_alignment_yaw_tolerance_rad', 0.10, immutable)
        self.declare_parameter('stop_alignment_linear_speed_tolerance_mps', 0.03, immutable)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('pose_timeout_sec', 1.0)
        self.declare_parameter('odom_timeout_sec', 1.0)
        self.declare_parameter('follower_timeout_sec', 1.0, immutable)
        self.declare_parameter('obstacle_timeout_sec', 0.0)
        self.declare_parameter('road_block_hold_sec', 5.0)

        # 旧実装の固定相当をパラメータ化
        self.declare_parameter('robot_width', 0.6)
        self.declare_parameter('safety_distance', 0.8)
        self.declare_parameter('min_obstacle_distance', 0.5)
        self.declare_parameter('obst_max_dist', 5.0)
        source_descriptor = ParameterDescriptor(
            description='障害物距離の取得モードを指定します',
            additional_constraints="must be either 'scan' or 'hint'",
        )
        self.declare_parameter('obstacle_distance_mode', 'hint', source_descriptor)

        self.declare_parameter('marker_frame', 'map')

        # ログ
        self.declare_parameter('log_csv_path', os.path.join(os.path.expanduser('~'), 'control_log.csv'))

        # --- パラメータ取得 ---
        self.max_v: float = float(self.get_parameter('max_vel').value)
        self.max_w: float = float(self.get_parameter('max_w').value)
        self.max_a_v: float = float(self.get_parameter('max_acc_v').value)
        self.max_a_w: float = float(self.get_parameter('max_acc_w').value)
        self.pos_tol: float = float(self.get_parameter('pos_tol').value)
        self.pos_tol_exit_margin: float = float(
            self.get_parameter('pos_tol_exit_margin').value
        )
        if self.pos_tol_exit_margin < 0.0:
            self.get_logger().warn('pos_tol_exit_margin が負値のため 0 に切り上げます。')
            self.pos_tol_exit_margin = 0.0
        self.ang_tol: float = float(self.get_parameter('ang_tol').value)
        self.stop_alignment_yaw_tolerance_rad = float(
            self.get_parameter('stop_alignment_yaw_tolerance_rad').value)
        self.stop_alignment_linear_speed_tolerance_mps = float(
            self.get_parameter('stop_alignment_linear_speed_tolerance_mps').value)
        if not (math.isfinite(self.stop_alignment_yaw_tolerance_rad)
                and 0.0 < self.stop_alignment_yaw_tolerance_rad < math.pi):
            raise ValueError('stop_alignment_yaw_tolerance_radは0より大きくπ未満の有限値が必要')
        if not (math.isfinite(self.stop_alignment_linear_speed_tolerance_mps)
                and self.stop_alignment_linear_speed_tolerance_mps > 0.0):
            raise ValueError('stop_alignment_linear_speed_tolerance_mpsは正の有限値が必要')
        self.control_rate_hz: float = float(self.get_parameter('control_rate_hz').value)
        self.max_decel_v = float(self.get_parameter('max_decel_v').value)
        self.braking_delay_sec = float(self.get_parameter('braking_delay_sec').value)
        validate_limits(self.max_v, self.max_w, self.max_a_v, self.max_a_w,
                        self.max_decel_v, self.braking_delay_sec, self.control_rate_hz)
        self.dt: float = 1.0 / self.control_rate_hz
        self.road_block_hold_sec: float = float(self.get_parameter('road_block_hold_sec').value)
        if self.road_block_hold_sec < 0.0:
            self.get_logger().warn('road_block_hold_sec が負値のため 0 に切り上げます。')
            self.road_block_hold_sec = 0.0

        self.robot_width: float = float(self.get_parameter('robot_width').value)
        self.safety_distance: float = float(self.get_parameter('safety_distance').value)
        self.min_obstacle_distance: float = float(self.get_parameter('min_obstacle_distance').value)
        self.obst_max_dist: float = float(self.get_parameter('obst_max_dist').value)
        source_param = str(self.get_parameter('obstacle_distance_mode').value)
        self.obstacle_distance_mode: str = source_param.lower()
        if self.obstacle_distance_mode not in {'scan', 'hint'}:
            self.get_logger().warn(
                'obstacle_distance_mode は scan/hint のみを許容します。hint を使用します。'
            )
            self.obstacle_distance_mode = 'hint'
        self.marker_frame: str = str(self.get_parameter('marker_frame').value)

        self.log_csv_path: str = str(self.get_parameter('log_csv_path').value)

        # --- 通信に用いるトピック名（リマップ前の既定値） ---
        scan_topic = 'scan'
        odom_topic = 'odom'
        pose_enu_topic = 'localization/pose_enu'
        goal_topic = 'follower_state'
        road_block_topic = 'road_blocked'
        active_route_topic = 'active_route'
        # リマップでの変更を確実に反映させるため、既定は相対名とする
        cmd_vel_topic = 'cmd_vel'
        marker_topic = 'direction_marker'
        hint_topic = 'obstacle_avoidance_hint'

        # --- 角速度用 PID（旧実装値を踏襲） ---
        self.kp_w: float = 0.65
        self.ki_w: float = 0.001
        self.kd_w: float = 0.02
        self.integral_w: float = 0.0
        self.prev_yaw_error: float = 0.0
        self.integral_w_limit: float = self.max_w / max(self.ki_w, 1.0e-6)

        # --- 内部状態 ---
        timeouts = {
            'pose': float(self.get_parameter('pose_timeout_sec').value),
            'odom': float(self.get_parameter('odom_timeout_sec').value),
        }
        obstacle_timeout = float(self.get_parameter('obstacle_timeout_sec').value)
        if not math.isfinite(obstacle_timeout) or obstacle_timeout < 0.:
            raise ValueError('obstacle_timeout_secは有限の非負秒数が必要')
        if obstacle_timeout > 0.:
            timeouts['obstacle'] = obstacle_timeout
        self.require_motion_limits = bool(self.get_parameter('require_motion_limits').value)
        if self.require_motion_limits:
            timeouts['motion_limits'] = 0.5
        self.input_watchdog = InputWatchdog(timeouts)
        if self.require_motion_limits:
            self.limits_sub = self.create_subscription(
                MotionLimits, '/motion_limits', self.on_motion_limits, 1)
        self._stale_inputs: tuple[str, ...] = ()
        self.current_pose: Optional[Pose] = None
        self.current_velocity: Optional[Twist] = None
        self.current_goal: Optional[Pose] = None
        self._follower_control_state: str = ''
        self._resume_target_gate = ResumeTargetGate()
        self._target_guard = TargetGuard(float(self.get_parameter('follower_timeout_sec').value))
        self.obstacle_distance: Optional[float] = None
        self.prev_cmd_vel: Twist = Twist()  # 前回のcmd_vel（odometry代替用）
        self._goal_sequence: int = 0
        self._road_block_active: bool = False
        self._road_block_stop_until: Optional[float] = None
        self._road_block_goal_sequence: Optional[int] = None
        self._road_block_release_candidate_sequence: Optional[int] = None
        self._road_block_release_by_false: bool = False
        self.current_route_version: Optional[int] = None
        self._route_frame: str = ''
        self._road_block_route_version: Optional[int] = None
        self._road_block_release_candidate_route_version: Optional[int] = None
        self._last_goal_stamp: Optional[Tuple[int, int]] = None
        self._road_block_goal_stamp: Optional[Tuple[int, int]] = None
        self._road_block_release_candidate_stamp: Optional[Tuple[int, int]] = None
        # 位置許容範囲へ入ったことをヒステリシス付きで保持するフラグ。
        self._within_goal_pos_tolerance: bool = False
        # 目標角度の許容範囲へ入ったことを保持するフラグ。
        self._within_goal_ang_tolerance: bool = False

        # --- Publisher/Subscriber の設定 ---
        # /cmd_vel は Reliable/Volatile で十分
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, pub_qos)
        self.control_status_pub = self.create_publisher(NavigationStatus, 'navigation_status', 10)

        # Marker は 1 深度で十分
        marker_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.marker_pub = self.create_publisher(Marker, marker_topic, marker_qos)

        # 購読（pose_enu, odom, follower_state は RELIABLE、scan は SensorDataQoS）
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, pose_enu_topic, self.on_pose_enu, 10)
        # 状態・世代・目標を同一heartbeatで検査する。表示用active_targetは購読しない。
        self.create_subscription(Bool, road_block_topic, self.on_road_blocked, 10)
        route_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Route, active_route_topic, self.on_active_route, route_qos)
        self.create_subscription(FollowerState, 'follower_state', self.on_resume_follower, 10)
        if self.obstacle_distance_mode == 'scan':
            self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        else:
            hint_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.create_subscription(
                ObstacleAvoidanceHint, hint_topic, self.on_hint, hint_qos
            )
        
        # --- リマップ後の名称を保持（ログや診断用） ---
        self.scan_topic_name = self._resolve_topic_name(scan_topic)
        self.odom_topic_name = self._resolve_topic_name(odom_topic)
        self.pose_enu_topic_name = self._resolve_topic_name(pose_enu_topic)
        self.goal_topic_name = self._resolve_topic_name(goal_topic)
        self.road_block_topic_name = self._resolve_topic_name(road_block_topic)
        self.active_route_topic_name = self._resolve_topic_name(active_route_topic)
        self.cmd_vel_topic_name = self._resolve_topic_name(cmd_vel_topic)
        self.marker_topic_name = self._resolve_topic_name(marker_topic)
        self.hint_topic_name = self._resolve_topic_name(hint_topic)

        if self.obstacle_distance_mode == 'scan':
            self.get_logger().info(f'障害物距離ソース: {self.scan_topic_name}')
        else:
            self.get_logger().info(f'障害物距離ソース: {self.hint_topic_name}')

        # 自己申告診断。生存はreporterのタイマーが回ることで表される。
        self._diagnostics = DiagnosticReporter(self)
        report_alive(self._diagnostics)

        # --- 制御タイマー ---
        self.timer = self.create_timer(self.dt, self.on_timer)
        self.goal_log_timer = self.create_timer(1.0, self._log_goal_status)

        # --- CSV ログ準備 ---
        try:
            self._log_fp = open(self.log_csv_path, 'w', encoding='utf-8')
            header = (
                'timestamp,'
                'v_current,w_current,'
                'v_desired,w_desired,'
                'distance_error,angle_diff,'
                'angle_scaling,v_desired_scaled,'
                'obstacle_distance\n'
            )
            self._log_fp.write(header)
            self._log_fp.flush()
            self.get_logger().info(f'CSVログ出力: {self.log_csv_path}')
        except Exception as e:  # noqa: BLE001
            self._log_fp = None
            self.get_logger().warn(f'CSVログを開けませんでした: {e}')

        self.get_logger().info('robot_navigator 起動（ROS2 rclpy）')

    def _resolve_topic_name(self, name: str) -> str:
        """リマップ適用後のトピック名を取得する。"""

        try:
            return self.resolve_topic_name(name)
        except AttributeError:
            return name

    def _input_time_seconds(self) -> float:
        """模擬はROS時刻、実機は単調時計で受信期限を測る。計算の遅さを欠測にしない。"""
        if self.get_parameter('use_sim_time').value:
            return self.get_clock().now().nanoseconds*1e-9
        return time.monotonic()

    # -------------------- コールバック群 --------------------
    def on_odom(self, msg: Odometry) -> None:
        """/odom から現在速度を保持する。"""
        velocity = msg.twist.twist
        if not all(math.isfinite(v) for v in (
                velocity.linear.x, velocity.linear.y, velocity.linear.z,
                velocity.angular.x, velocity.angular.y, velocity.angular.z)):
            RobotNavigator._reject_motion_input(self, 'odom')
            return
        self.current_velocity = velocity
        self.input_watchdog.receive('odom', self._input_time_seconds())

    def on_pose_enu(self, msg: PoseWithCovarianceStamped) -> None:
        """/localization/pose_enu から現在姿勢（Pose）を保持する。"""
        pose = msg.pose.pose
        p, q = pose.position, pose.orientation
        if (not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > 1e-3):
            RobotNavigator._reject_motion_input(self, 'pose')
            return
        self.current_pose = pose
        self.input_watchdog.receive('pose', self._input_time_seconds())

    def _reject_motion_input(self, name: str) -> None:
        """不正な自己位置・速度を欠測として扱い、走行許可後は明示復旧を要求する。"""
        self.input_watchdog.last_received.pop(name, None)
        if name == 'pose':
            self.current_pose = None
        else:
            self.current_velocity = None
        if self._target_guard.ever_authorized:
            ros_now = self.get_clock().now().nanoseconds * 1e-9
            self._target_guard.fault('input_invalid', ros_now)
        RobotNavigator._invalidate_goal(self, 'input_invalid')
        self.get_logger().warn(
            f'{name}の不正な値を受信したため停止します', throttle_duration_sec=2.0)

    def _accept_follower_target(self, msg: PoseStamped) -> None:
        """有効性検査済みのfollower目標を保持し、指令変更時に制御器を初期化する。"""
        stamp = msg.header.stamp
        stamp_tuple = (
            int(getattr(stamp, "sec", 0)),
            int(getattr(stamp, "nanosec", 0)),
        )
        previous_stamp = self._last_goal_stamp
        stamp_changed = previous_stamp != stamp_tuple

        stamp_seconds = stamp_tuple[0] + stamp_tuple[1] * 1e-9
        if not self._resume_target_gate.accept_target(stamp_seconds):
            return
        self.current_goal = msg.pose
        if stamp_changed:
            self._goal_sequence += 1
            # 目標が更新された場合は PID 積分項をリセットし、残留バイアスを避ける。
            self.integral_w = 0.0
            self.prev_yaw_error = 0.0
            # 新しい目標では到達判定フラグもクリアする。
            self._within_goal_pos_tolerance = False
            self._within_goal_ang_tolerance = False

        if self._road_block_active and stamp_changed:
            # road_blocked 停止明けは header.stamp が変化した指示のみ解除候補とみなす。
            self._road_block_release_candidate_sequence = self._goal_sequence
            self._road_block_release_candidate_stamp = stamp_tuple

        self._last_goal_stamp = stamp_tuple

    def on_active_route(self, msg: Route) -> None:
        """active_route メッセージを受信し、バージョン更新を監視する。"""
        version_value = int(getattr(msg, 'version', 0) or 0)
        issued = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._route_frame = msg.header.frame_id
        changed = self._target_guard.route(version_value, issued)
        if bool(getattr(msg, 'require_manual_start', False)):
            self._resume_target_gate.hold(version_value, issued)
        elif changed:
            self._resume_target_gate = ResumeTargetGate()
        if changed or msg.require_manual_start:
            RobotNavigator._invalidate_goal(self, 'route_pending')
        self.current_route_version = version_value if version_value > 0 else None
        if not self._road_block_active or self.current_route_version is None:
            return

        if self._road_block_route_version is None:
            self._road_block_route_version = self.current_route_version
            return

        if self.current_route_version != self._road_block_route_version:
            self._road_block_release_candidate_route_version = self.current_route_version

    def on_resume_follower(self, msg: FollowerState) -> None:
        """同一周期の状態と目標を受理し、異常・待機では保持目標を破棄する。"""
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        input_now = self._input_time_seconds()
        target = msg.target
        p, q = target.pose.position, target.pose.orientation
        pose_valid = (
            bool(self._route_frame) and target.header.frame_id == self._route_frame
            and all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) <= 1e-3
        )
        accepted = self._target_guard.receive(
            version=msg.route_version, state=msg.state,
            issued=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            now=input_now, ros_now=ros_now,
            target_valid=msg.target_valid and pose_valid,
            target_stamp=target.header.stamp.sec + target.header.stamp.nanosec * 1e-9,
            manual_start_stamp=msg.manual_start_stamp.sec + msg.manual_start_stamp.nanosec * 1e-9,
            inputs_ready=not self.input_watchdog.stale_inputs(input_now),
        )
        if not accepted:
            RobotNavigator._invalidate_goal(self, self._target_guard.reason)
            return
        if getattr(self, '_follower_control_state', '') != msg.state:
            # 同じ目標stampでも、位置追従と停止点の旋回では制御履歴を共有しない。
            self.integral_w = self.prev_yaw_error = 0.0
            self._within_goal_pos_tolerance = self._within_goal_ang_tolerance = False
        self._follower_control_state = msg.state
        self._recovery_motion = getattr(msg, 'obstacle_phase', '') in (
            'recovery_executing','recovery_local_avoiding','recovery_returning')
        self._resume_target_gate.update_follower(msg.route_version, msg.state)
        RobotNavigator._accept_follower_target(self, target)

    def _invalidate_goal(self, reason: str) -> None:
        """残留目標・制御積分・到達判定を破棄し、ゼロ速度を報告する。"""
        self.current_goal = None
        self._follower_control_state = ''
        self._last_goal_stamp = None
        self._road_block_release_candidate_sequence = None
        self._road_block_release_candidate_stamp = None
        self.integral_w = self.prev_yaw_error = 0.0
        self._within_goal_pos_tolerance = self._within_goal_ang_tolerance = False
        self.prev_cmd_vel = Twist()
        self.cmd_pub.publish(Twist())
        state = 'input_stale' if reason in ('follower_timeout', 'input_stale') else 'waiting_input'
        RobotNavigator.publish_control_status(self, Twist(), state, reason)

    def on_road_blocked(self, msg: Bool) -> None:
        """道路封鎖イベントを受信し、停止制御フラグを更新する。"""
        now = time.monotonic()
        blocked = bool(getattr(msg, 'data', False))
        if blocked:
            self._road_block_active = True
            self._road_block_stop_until = now + self.road_block_hold_sec
            self._road_block_goal_sequence = self._goal_sequence
            self._road_block_release_candidate_sequence = None
            self._road_block_release_by_false = False
            self._road_block_route_version = self.current_route_version
            self._road_block_release_candidate_route_version = None
            self._road_block_goal_stamp = self._last_goal_stamp
            self._road_block_release_candidate_stamp = None
            self.get_logger().warn(
                f'road_blocked=True を受信。{self.road_block_hold_sec:.1f}秒間停止します。',
            )
        else:
            if self._road_block_active:
                hold_until = now + self.road_block_hold_sec
                if self._road_block_stop_until is None:
                    self._road_block_stop_until = hold_until
                else:
                    self._road_block_stop_until = max(self._road_block_stop_until, hold_until)
                self._road_block_release_candidate_sequence = self._goal_sequence
                self._road_block_release_candidate_route_version = self.current_route_version
                self._road_block_release_candidate_stamp = self._last_goal_stamp
                self._road_block_release_by_false = True
                self.get_logger().info(
                    'road_blocked=False を受信しました。停止解除条件の再評価を待ちます。',
                )
            else:
                self.get_logger().info(
                    'road_blocked=False を受信しましたが停止状態ではありません。',
                )

    def on_scan(self, msg: LaserScan) -> None:
        """/scan を処理して、前方矩形ウィンドウ内の最小前方距離を更新する。"""
        if 'obstacle' in self.input_watchdog.timeouts:
            self.input_watchdog.receive('obstacle', self._input_time_seconds())
        # ロボット幅の半分と検出最大距離を用意
        half_width = self.robot_width / 2.0
        max_detection_distance = self.obst_max_dist

        x_min: Optional[float] = None

        angle = msg.angle_min
        for r in msg.ranges:
            # 無効値を除外
            if r is None or r <= 0.0 or math.isinf(r) or math.isnan(r):
                angle += msg.angle_increment
                continue

            # ビーム角度に基づく機体座標での投影
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            # 前方矩形: 0 < x <= max_dist, |y| <= width/2
            if 0.0 < x <= max_detection_distance and abs(y) <= half_width:
                if x_min is None or x < x_min:
                    x_min = x

            angle += msg.angle_increment

        self._apply_obstacle_distance(x_min)

    def on_hint(self, msg: ObstacleAvoidanceHint) -> None:
        """ヒントメッセージから障害物距離を更新する。"""
        if 'obstacle' in self.input_watchdog.timeouts:
            self.input_watchdog.receive('obstacle', self._input_time_seconds())
        distance: Optional[float]
        if (
            msg.front_clearance_m is None
            or math.isinf(msg.front_clearance_m)
            or math.isnan(msg.front_clearance_m)
        ):
            distance = None
        else:
            distance = float(msg.front_clearance_m)
        self._apply_obstacle_distance(distance)

    def _apply_obstacle_distance(self, distance: Optional[float]) -> None:
        """障害物距離を正規化して内部状態へ反映する。"""
        if distance is None:
            self.obstacle_distance = None
            return

        if distance <= 0.0 or math.isnan(distance) or math.isinf(distance):
            self.obstacle_distance = None
            return

        self.obstacle_distance = float(distance)

    def on_motion_limits(self, msg: MotionLimits) -> None:
        """Reject mismatched or stale driver contracts before authorizing motion."""
        age = (self.get_clock().now().nanoseconds * 1e-9 -
               (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9))
        compatible = driver_compatible(msg, self.max_v, self.max_w, self.max_a_v,
                                       self.max_a_w, self.max_decel_v)
        if compatible and 0.0 <= age < 0.5:
            self.input_watchdog.receive('motion_limits', self._input_time_seconds())
        else:
            self.input_watchdog.last_received.pop('motion_limits', None)
            self.get_logger().error('ドライバの実効制限が不整合または古いため走行を許可しません',
                                    throttle_duration_sec=2.0)

    # -------------------- 制御ループ --------------------
    def on_timer(self) -> None:
        """周期制御ロジック。必要な入力が揃ったら cmd_vel と Marker を発行し、CSV ログを追記する。"""
        now = self._input_time_seconds()
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        self._target_guard.expire(now, ros_now)
        stale = self.input_watchdog.stale_inputs(now)
        if stale:
            if stale != self._stale_inputs:
                self.get_logger().warn(f'入力未受信・途絶のため停止します: {", ".join(stale)}')
            self._stale_inputs = stale
            if self._target_guard.ever_authorized:
                self._target_guard.fault('input_stale', ros_now)
            RobotNavigator._invalidate_goal(self, 'input_stale')
            RobotNavigator.publish_control_status(self, Twist(), 'input_stale', ','.join(stale))
            return
        if self._stale_inputs:
            self.get_logger().info('自己位置・odom の受信が復帰しました')
            self._stale_inputs = ()
        if not self._target_guard.valid:
            RobotNavigator._invalidate_goal(self, self._target_guard.reason)
            self.get_logger().warn(
                '追従目標を失効して停止中: ' + self._target_guard.reason
                + ('。状態復帰を確認し、自律走行開始／再開を押してください。'
                   if self._target_guard.recovery_required else ''),
                throttle_duration_sec=2.0,
            )
            return
        if self._should_stop_due_to_road_block():
            self._publish_stop_for_road_block()
            return

        if not (self.current_pose and self.current_velocity and self.current_goal):
            # 必要入力が揃わない場合は停止指令
            self._publish_stop_with_throttle()
            return

        cmd_vel, dbg = self.compute_time_optimal_cmd_vel(
            current_pose=self.current_pose,
            current_velocity=self.current_velocity,
            target_pose=self.current_goal,
        )

        # 指令を発行
        self.cmd_pub.publish(cmd_vel)
        RobotNavigator.publish_control_status(self, cmd_vel,
            'obstacle_stop' if dbg['obstacle_stop'] else
            'aligning_stop' if dbg['aligning_stop'] else
            'target_reached' if dbg['target_reached'] else 'tracking',
            'braking' if dbg['alignment_braking'] else '')

        # 前回のcmd_velを保存（odometryがない場合の代替用）
        self.prev_cmd_vel = cmd_vel

        # 進行方向の可視化
        self.publish_direction_marker(self.current_pose, dbg['v_desired'], dbg['w_desired'])

        # CSV ログ（可能なら）
        if self._log_fp:
            obst = '' if dbg['obstacle_distance'] is None else f"{dbg['obstacle_distance']:.6f}"
            line = (
                f"{dbg['timestamp']:.3f},"
                f"{dbg['v_current']:.6f},{dbg['w_current']:.6f},"
                f"{dbg['v_desired']:.6f},{dbg['w_desired']:.6f},"
                f"{dbg['distance_error']:.6f},{dbg['angle_diff']:.6f},"
                f"{dbg['angle_scaling']:.6f},{dbg['v_desired_scaled']:.6f},"
                f"{obst}\n"
            )
            self._log_fp.write(line)
            self._log_fp.flush()

    def _publish_stop_with_throttle(self) -> None:
        """入力未揃い時の安全停止（5秒スロットルの WARN ログ付き）。"""
        self.get_logger().warn(
            f"データ待ち（{self.pose_enu_topic_name}, {self.odom_topic_name}, {self.goal_topic_name})",
            throttle_duration_sec=5.0,
        )
        self.cmd_pub.publish(Twist())
        RobotNavigator.publish_control_status(self, Twist(), 'waiting_input')

    def _publish_stop_for_road_block(self) -> None:
        """道路封鎖対応の停止指令と状況ログを出力する。"""
        now = time.monotonic()
        wait_reason = 'タイマ満了待ち'
        if self._road_block_stop_until is not None and now >= self._road_block_stop_until:
            pending: list[str] = []
            if not self._has_goal_release_candidate():
                pending.append('follower目標更新待ち')
            if not self._has_route_release_candidate():
                pending.append('active_route更新待ち')
            wait_reason = '・'.join(pending) if pending else '解除判定処理中'
        self.get_logger().warn(
            f'road_blocked停止中（{wait_reason}）',
            throttle_duration_sec=1.0,
        )
        self.cmd_pub.publish(Twist())
        RobotNavigator.publish_control_status(self, Twist(), 'road_blocked')

    def publish_control_status(self, cmd, state, reason='') -> None:
        """Report the selected control decision without affecting the command."""
        publisher = getattr(self, 'control_status_pub', None)
        if publisher is None:
            return
        message = NavigationStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.state = state
        message.reason = reason
        message.commanded_linear_x = float(cmd.linear.x)
        message.commanded_angular_z = float(cmd.angular.z)
        publisher.publish(message)

    def _should_stop_due_to_road_block(self) -> bool:
        """道路封鎖イベントによる停止継続が必要か判定する。"""
        if not self._road_block_active:
            return False

        now = time.monotonic()
        if self._road_block_stop_until is not None and now < self._road_block_stop_until:
            return True

        # active_route の更新有無にかかわらず、有効なfollower目標の更新を必須条件とする。
        if not self._has_goal_release_candidate():
            return True

        self._reset_road_block_state()
        self.get_logger().info('road_blocked解除条件を満たしたため制御を再開します。')
        return False

    def _has_goal_release_candidate(self) -> bool:
        """有効なfollower目標の更新により解除条件が満たされたか判定する。"""
        if self._road_block_release_candidate_stamp is None:
            return False
        if self._road_block_release_by_false:
            return True
        if (
            self._road_block_goal_stamp is not None
            and self._road_block_release_candidate_stamp == self._road_block_goal_stamp
        ):
            return False
        goal_sequence_threshold = self._road_block_goal_sequence or 0
        release_sequence = self._road_block_release_candidate_sequence
        return release_sequence is not None and release_sequence > goal_sequence_threshold

    def _has_route_release_candidate(self) -> bool:
        """active_route の更新により解除条件が満たされたか判定する。"""
        if self._road_block_release_candidate_route_version is None:
            return False
        if self._road_block_route_version is None:
            return True
        return self._road_block_release_candidate_route_version != self._road_block_route_version

    def _reset_road_block_state(self) -> None:
        """道路封鎖制御用の内部状態を初期化する。"""
        self._road_block_active = False
        self._road_block_stop_until = None
        self._road_block_goal_sequence = None
        self._road_block_release_candidate_sequence = None
        self._road_block_release_by_false = False
        self._road_block_route_version = None
        self._road_block_release_candidate_route_version = None
        self._road_block_goal_stamp = None
        self._road_block_release_candidate_stamp = None

    def _log_goal_status(self) -> None:
        """有効なfollower目標の座標と距離を 1 秒周期で INFO ログ出力する。"""
        if not self.current_goal:
            self.get_logger().info(
                f"follower目標待機中: 有効目標未受信（{self.goal_topic_name}）",
            )
            return

        goal_pos = self.current_goal.position
        if self.current_pose:
            pose_pos = self.current_pose.position
            distance = math.hypot(goal_pos.x - pose_pos.x, goal_pos.y - pose_pos.y)

            current_yaw = self.quaternion_to_yaw(self.current_pose.orientation)
            target_yaw = self.quaternion_to_yaw(self.current_goal.orientation)
            bearing = math.atan2(goal_pos.y - pose_pos.y, goal_pos.x - pose_pos.x)
            yaw_error = self.normalize_angle(bearing - current_yaw)
            if (distance <= self.pos_tol
                    or self._follower_control_state in ('ALIGNING_STOP', 'OBSERVING_SIDE')):
                yaw_error = self.normalize_angle(target_yaw - current_yaw)

            angle_error_deg = math.degrees(yaw_error)

            self.get_logger().info(
                f"follower target: x={goal_pos.x:.3f}, y={goal_pos.y:.3f} / 距離={distance:.3f}m"
                f" / 角度誤差={angle_error_deg:.2f}°",
            )
        else:
            self.get_logger().info(
                f"follower target: x={goal_pos.x:.3f}, y={goal_pos.y:.3f}"
                " / 現在位置未取得のため距離・角度不明",
            )

    # -------------------- ユーティリティ --------------------
    @staticmethod
    def quaternion_to_yaw(q) -> float:
        """クォータニオンからヨー角を計算する。

        Args:
            q: geometry_msgs/Quaternion

        Returns:
            float: [-pi, pi] の範囲のヨー角 [rad]。
        """
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw

    @staticmethod
    def normalize_angle(angle: float) -> float:
        """角度を [-pi, pi] に正規化する。"""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    # -------------------- コア計算 --------------------
    def compute_time_optimal_cmd_vel(
        self,
        current_pose: Pose,
        current_velocity: Twist,
        target_pose: Pose,
    ) -> Tuple[Twist, Dict[str, float]]:
        """時間最適志向の近似ロジックで cmd_vel を算出する。

        - 角速度は PID で計算（旧実装のゲイン）
        - 線速度は角度差でスケールし、障害物距離に応じて減速/停止
        - 加速度制限は線速度の上昇側を dt*max_acc_v で制限（旧実装踏襲）

        Args:
            current_pose: 現在姿勢。
            current_velocity: 現在速度。
            target_pose: 目標姿勢。

        Returns:
            Tuple[Twist, Dict[str, float]]: 出力 Twist とデバッグ辞書。
        """
        # 現在速度を抽出（odometryがない場合は前回のcmd_velを使用）
        if current_velocity:
            v_current = float(current_velocity.linear.x)
            w_current = float(current_velocity.angular.z)
        else:
            v_current = float(self.prev_cmd_vel.linear.x)
            w_current = float(self.prev_cmd_vel.angular.z)

        # 位置・姿勢誤差を算出
        cx, cy = current_pose.position.x, current_pose.position.y
        tx, ty = target_pose.position.x, target_pose.position.y
        current_yaw = self.quaternion_to_yaw(current_pose.orientation)
        target_yaw = self.quaternion_to_yaw(target_pose.orientation)

        dx = tx - cx
        dy = ty - cy
        distance_error = math.hypot(dx, dy)
        aligning_stop = getattr(self, '_follower_control_state', '') in ('ALIGNING_STOP', 'OBSERVING_SIDE')
        recovery_motion = getattr(self, '_recovery_motion', False)
        # 回避目標ではfollowerの到達半径0.25mより内側まで追従する。
        precise_position = (getattr(self, '_follower_control_state', '') == 'AVOIDING'
                            or recovery_motion)
        position_tolerance = min(self.pos_tol, .20) if precise_position else self.pos_tol
        yaw_tolerance = (self.stop_alignment_yaw_tolerance_rad
                         if aligning_stop else self.ang_tol)

        if (not aligning_stop and not self._within_goal_pos_tolerance
                and distance_error <= position_tolerance):
            # 位置許容内に初めて入ったタイミングでフラグを設定する。
            # フラグの解除は新しい有効なfollower目標を受信した際にのみ行う。
            self._within_goal_pos_tolerance = True

        # 目標姿勢ではなく、目標位置へのベアリングで方向誤差を求める。
        # 旧ROS1実装同様、位置到達前に目標姿勢のヨー角を使うと、
        # ゴールを通過した際に進行方向を維持したまま離脱してしまう。
        target_bearing = math.atan2(dy, dx)
        # ALIGNING_STOPの位置は停止時の固定anchor。位置ずれを直進で補正しない。
        within_pos_tolerance = aligning_stop or self._within_goal_pos_tolerance
        if within_pos_tolerance:
            yaw_error = self.normalize_angle(target_yaw - current_yaw)
        else:
            yaw_error = self.normalize_angle(target_bearing - current_yaw)
        angle_diff = abs(yaw_error)

        if (
            within_pos_tolerance
            and not aligning_stop
            and not self._within_goal_ang_tolerance
            and abs(yaw_error) <= yaw_tolerance
        ):
            # 位置許容内で姿勢誤差も許容範囲に入ったタイミングでフラグを設定する。
            # フラグの解除は新しい有効なfollower目標を受信した際にのみ行う。
            self._within_goal_ang_tolerance = True

        # --- 角速度（PID + アンチワインドアップ）---
        prev_error = self.prev_yaw_error
        if prev_error * yaw_error < 0.0:
            # 誤差符号が反転した場合は積分項をリセットし、飽和からの回復を早める。
            self.integral_w = 0.0

        integral_candidate = self.integral_w + yaw_error * self.dt
        integral_candidate = max(
            -self.integral_w_limit,
            min(self.integral_w_limit, integral_candidate),
        )
        derivative_w = (yaw_error - prev_error) / self.dt
        w_unsat = (
            self.kp_w * yaw_error
            + self.ki_w * integral_candidate
            + self.kd_w * derivative_w
        )

        if w_unsat > self.max_w:
            w_desired = self.max_w
            if yaw_error < 0.0:
                # 逆方向に誤差が出ている場合のみ積分を更新し、復帰を促す。
                self.integral_w = integral_candidate
        elif w_unsat < -self.max_w:
            w_desired = -self.max_w
            if yaw_error > 0.0:
                self.integral_w = integral_candidate
        else:
            w_desired = w_unsat
            self.integral_w = integral_candidate

        self.prev_yaw_error = yaw_error

        # --- 線速度（加速度上限 + 角度差スケール）---
        if distance_error > 0.0 and not within_pos_tolerance:
            # 上昇側の加速度制限（旧実装相当）
            v_ref = min(v_current + self.max_a_v * self.dt, self.max_v)
        else:
            v_ref = 0.0

        # 角度差に応じたスケール（旧実装：1 - |yaw|/pi を下限0でクリップ）
        angle_scaling = max(0.0, 1.0 - (angle_diff / math.pi))
        v_scaled = v_ref * angle_scaling
        motion_yaw_tolerance = .10 if recovery_motion else yaw_tolerance
        if recovery_motion:
            # 最終回復の直線区間に向きを合わせてから低速で進む。
            v_scaled = min(v_scaled, .2) if abs(yaw_error) <= motion_yaw_tolerance else 0.
            w_desired = max(-.3, min(.3, w_desired))

        # Stop at the target centre, allowing the existing position tolerance
        # to issue zero earlier. Include a control cycle plus pipeline budget.
        # Use measured/previous speed, never the heading-scaled command alone.
        delay = self.braking_delay_sec + self.dt
        previous_speed = float(self.prev_cmd_vel.linear.x)
        v_scaled = limit_for_stop(v_scaled, v_current, previous_speed,
                                  distance_error, self.max_decel_v, delay)

        obstacle_limited_stop = False
        if self.obstacle_distance is not None:
            before_obstacle_limit = v_scaled
            v_scaled = limit_for_stop(
                v_scaled, v_current, previous_speed,
                self.obstacle_distance - self.min_obstacle_distance,
                self.max_decel_v, delay)
            obstacle_limited_stop = (not within_pos_tolerance and v_scaled == 0.0
                                     and (before_obstacle_limit > 0.0 or
                                          self.obstacle_distance <= self.min_obstacle_distance))
            if v_scaled == 0.0 and abs(yaw_error) <= motion_yaw_tolerance:
                w_desired = 0.0

        if self._within_goal_ang_tolerance and not aligning_stop:
            # 位置許容内で角度許容に入った後のみ角速度を停止する。
            # 障害物検知での停止など、位置許容外のケースには影響しない。
            w_desired = 0.0
            self.integral_w = 0.0

        # 最大速度再チェック
        v_scaled = max(0.0, min(self.max_v, v_scaled))

        # ゴール到達判定（位置・角度の両方）
        if within_pos_tolerance and abs(yaw_error) <= yaw_tolerance:
            v_scaled = 0.0
            w_desired = 0.0
            self.integral_w = 0.0

        alignment_braking = (
            aligning_stop and (not math.isfinite(v_current)
                              or abs(v_current) > self.stop_alignment_linear_speed_tolerance_mps))
        if aligning_stop:
            v_scaled = 0.0
            if alignment_braking:
                # 停止半径に入った直後の残存直進を制動してから、その場旋回する。
                w_desired = 0.0
                self.integral_w = self.prev_yaw_error = 0.0

        # 出力メッセージ作成
        cmd = Twist()
        cmd.linear.x = float(v_scaled)
        cmd.angular.z = float(w_desired)

        dbg: Dict[str, float] = {
            'timestamp': time.time(),
            'v_current': v_current,
            'w_current': w_current,
            'v_desired': float(v_ref),
            'w_desired': float(w_desired),
            'distance_error': float(distance_error),
            'angle_diff': float(angle_diff),
            'angle_scaling': float(angle_scaling),
            'v_desired_scaled': float(v_scaled),
            'obstacle_distance': (None if self.obstacle_distance is None else float(self.obstacle_distance)),
            'obstacle_stop': bool(obstacle_limited_stop and abs(w_desired) < 1e-6),
            'target_reached': bool(within_pos_tolerance and abs(yaw_error) <= yaw_tolerance),
            'aligning_stop': aligning_stop,
            'alignment_braking': alignment_braking,
        }
        return cmd, dbg

    # -------------------- 可視化 --------------------
    def publish_direction_marker(self, current_pose: Pose, v_desired: float, w_desired: float) -> None:
        """進行方向の矢印 Marker を /direction_marker に発行する。

        Args:
            current_pose: 現在姿勢。
            v_desired: 計算された線速度。
            w_desired: 計算された角速度。
        """
        marker = Marker()
        marker.header.frame_id = self.marker_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'direction_marker'
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # 矢印の始点/終点（現在位置＋向き）
        yaw = self.quaternion_to_yaw(current_pose.orientation)
        start = Point(x=current_pose.position.x, y=current_pose.position.y, z=0.0)
        length = max(0.3, min(2.0, 0.5 + 0.5 * abs(v_desired)))  # 速度に応じ長さを少し変化
        end = Point(
            x=current_pose.position.x + length * math.cos(yaw),
            y=current_pose.position.y + length * math.sin(yaw),
            z=0.0,
        )
        marker.points = [start, end]

        # スケール（矢の太さ）
        marker.scale.x = 0.05  # シャフト直径
        marker.scale.y = 0.2   # ヘッド直径
        marker.scale.z = 0.0   # ヘッド長さ

        # 色（赤）
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime = Duration(seconds=0.0).to_msg()
        self.marker_pub.publish(marker)

    def publish_stop_command(self) -> None:
        """終了時に停止指令を送出し、再起動時の安全性を高める。"""
        stop_twist = Twist()
        stop_twist.linear.x = 0.0
        stop_twist.linear.y = 0.0
        stop_twist.linear.z = 0.0
        stop_twist.angular.x = 0.0
        stop_twist.angular.y = 0.0
        stop_twist.angular.z = 0.0
        self.get_logger().info('終了処理として cmd_vel に速度ゼロを publish します。')
        self.cmd_pub.publish(stop_twist)

    # -------------------- 終了処理 --------------------
    def destroy_node(self) -> bool:
        """ノード破棄時に停止指令を送り、ログファイルをクローズする。"""
        try:
            self.publish_stop_command()
            if hasattr(self, '_log_fp') and self._log_fp:
                self._log_fp.close()
        except Exception:
            pass
        return super().destroy_node()


def main() -> None:
    """エントリポイント。"""
    rclpy.init()
    node = RobotNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
