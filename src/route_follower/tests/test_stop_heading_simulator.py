"""隔離DDS上で実follower・navigator・同梱simulatorの停止方位合わせを確認する。

pytestから別プロセスを起動し、network/IPC namespace、ROS domain、topic名前空間を
隔離する。実車driverは起動しない。同梱simulatorは慣性なしの運動学モデルである。
"""

import csv
import hashlib
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time
from uuid import uuid4

WORKSPACE = Path(__file__).resolve().parents[3]
for package in ('route_follower', 'robot_navigator'):
    sys.path.insert(0, str(WORKSPACE / 'src' / package))

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int32
from tc_route_msgs.msg import FollowerState, NavigationStatus, Route, Waypoint

from robot_navigator.robot_navigator_node import RobotNavigator
from robot_navigator.robot_simulator_node import RobotSimulatorNode, quaternion_to_yaw
from route_follower.route_follower_node import RouteFollowerNode


def angle_error(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


def set_pose(message, x, y, yaw):
    message.position.x, message.position.y = float(x), float(y)
    message.orientation.z, message.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


class SimulationStack:
    """実ノード間の入出力をDDSで接続し、observerから計測する。"""

    def __init__(self, out_dir, initial_yaw_deg, stop_yaw_deg, distance, signal_stop, label):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.namespace = '/stop_heading_' + uuid4().hex
        self.label, self.signal_stop = label, signal_stop
        self.initial_yaw, self.stop_yaw = map(math.radians, (initial_yaw_deg, stop_yaw_deg))
        self.initial_x, self.initial_y = 1.0 - distance, 0.0
        self.started = time.monotonic()
        self.rows, self.state_samples, self.pose_samples, self.nav_samples = [], [], [], []
        self.state = self.pose = self.navigation = self.odom = None
        self.recog_flag = None
        self.executor = self.follower = self.navigator = self.simulator = self.peer = None
        args = ['--ros-args', '--log-level', 'error', '-r', '__ns:=' + self.namespace]
        absolute_topics = {
            '/cmd_vel': 'cmd_vel', '/odom': 'odom',
            '/motion_limits': 'motion_limits',
            '/active_target': 'sim_initial_pose',
            '/localization/pose_enu': 'localization/pose_enu',
            '/localization/pose_enu_glitch_trigger': 'glitch',
            '/tf': 'tf', '/tf_static': 'tf_static', '/diagnostics': 'diagnostics',
            '/rosout': 'rosout', '/parameter_events': 'parameter_events',
        }
        for source, destination in absolute_topics.items():
            args += ['-r', source + ':=' + self.namespace + '/' + destination]
        parameters = {
            'start_immediately': 'false', 'control_rate_hz': '20.0',
            'cycle_hz': '40.0', 'timer_publish_odom_ms': '25', 'publish_tf': 'false',
            'pose_noise_std_m': '0.0', 'yaw_noise_std_deg': '0.0',
            'glitch_radius_min_m': '0.0', 'glitch_radius_max_m': '0.0',
            'glitch_yaw_min_deg': '20.0', 'glitch_yaw_max_deg': '20.0',
            'glitch_wait_after_stop_sec': '0.0', 'glitch_cooldown_sec': '0.0',
            'require_motion_limits': 'true', 'obstacle_timeout_sec': '0.0',
            'log_csv_path': str(self.out_dir / (label + '_controller.csv')),
        }
        for name, value in parameters.items():
            args += ['-p', name + ':=' + value]
        rclpy.init(args=args)
        try:
            self.follower = RouteFollowerNode()
            self.navigator = RobotNavigator()
            self.simulator = RobotSimulatorNode()
            self.peer = rclpy.create_node('simulation_observer')
            self.executor = SingleThreadedExecutor()
            for node in (self.follower, self.navigator, self.simulator, self.peer):
                self.executor.add_node(node)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.route_pub = self.peer.create_publisher(Route, 'active_route', latched)
            self.manual_pub = self.peer.create_publisher(Bool, 'manual_start', 10)
            self.signal_pub = self.peer.create_publisher(Int32, 'sig_recog', 10)
            self.seed_pub = self.peer.create_publisher(PoseStamped, 'sim_initial_pose', 10)
            self.glitch_pub = self.peer.create_publisher(Bool, 'glitch', 10)
            for kind, cls, topic in (
                ('follower', FollowerState, 'follower_state'),
                ('pose', PoseWithCovarianceStamped, 'localization/pose_enu'),
                ('navigation', NavigationStatus, 'navigation_status'),
                ('command', Twist, 'cmd_vel'), ('odom', Odometry, 'odom'),
                ('recognition', Int32, 'recog_flag'),
            ):
                self.peer.create_subscription(cls, topic,
                    lambda message, event=kind: self.record(event, message), 10)
            self.spin_until(lambda: self.seed_pub.get_subscription_count() == 1
                            and self.route_pub.get_subscription_count() == 2
                            and self.manual_pub.get_subscription_count() == 1, 5.0)
            # 同じ隔離workerで直前に破棄したaction endpointのdiscovery反映を待つ。
            self.spin_until(lambda: all(name.startswith(self.namespace + '/')
                            for name, _ in self.peer.get_topic_names_and_types()), 5.0)
            topics = [name for name, _ in self.peer.get_topic_names_and_types()]
            assert all(name.startswith(self.namespace + '/') for name in topics), topics
        except BaseException:
            self.close()
            raise

    def record(self, kind, message):
        elapsed = time.monotonic() - self.started
        if kind == 'follower':
            self.state = message
            self.state_samples.append((elapsed, message))
        elif kind == 'pose':
            self.pose = message.pose.pose
            self.pose_samples.append((elapsed, self.pose))
        elif kind == 'navigation':
            self.navigation = message
            self.nav_samples.append((elapsed, message))
        elif kind == 'recognition':
            self.recog_flag = message.data
        elif kind == 'odom':
            self.odom = message
        row = dict(seconds=elapsed, timestamp=time.time(), event=kind,
                   state=self.state.state if self.state else '',
                   index=self.state.active_waypoint_index if self.state else -1,
                   x=self.pose.position.x if self.pose else '',
                   y=self.pose.position.y if self.pose else '',
                   yaw_deg=math.degrees(quaternion_to_yaw(self.pose.orientation)) if self.pose else '',
                   target_yaw_deg=math.degrees(self.stop_yaw),
                   v_odom=self.odom.twist.twist.linear.x if self.odom else '',
                   w_odom=self.odom.twist.twist.angular.z if self.odom else '',
                   v_cmd=self.navigation.commanded_linear_x if self.navigation else '',
                   w_cmd=self.navigation.commanded_angular_z if self.navigation else '',
                   recog_flag=self.recog_flag,
                   navigation=self.navigation.state if self.navigation else '',
                   reason=self.navigation.reason if self.navigation else '',
                   linear_x='', angular_z='')
        if kind == 'command':
            row.update(linear_x=message.linear.x, angular_z=message.angular.z)
            row.update(v_cmd=message.linear.x, w_cmd=message.angular.z)
        elif kind == 'navigation':
            row.update(linear_x=message.commanded_linear_x, angular_z=message.commanded_angular_z)
        self.rows.append(row)

    def spin_until(self, predicate, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.01)
            if predicate():
                return
        raise AssertionError(f'{self.label} timeout: follower={self.state}, nav={self.navigation}')

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.01)

    def make_route(self):
        route = Route(version=700, require_manual_start=True)
        route.header.frame_id = 'map'
        route.start_waypoint_label = self.label
        stop = Waypoint(index=0, label=self.label, has_pose_enu=True,
                        signal_stop=self.signal_stop, line_stop=not self.signal_stop)
        set_pose(stop.pose, 1.0, 0.0, self.stop_yaw)
        after = Waypoint(index=1, label='after_stop', has_pose_enu=True)
        set_pose(after.pose, 1.0 + 5 * math.cos(self.stop_yaw),
                 5 * math.sin(self.stop_yaw), self.stop_yaw)
        route.waypoints = [stop, after]
        return route

    def publish_route(self, route):
        route.header.stamp = self.peer.get_clock().now().to_msg()
        self.route_pub.publish(route)

    def initialize(self):
        seed = PoseStamped()
        seed.header.frame_id = 'map'
        seed.header.stamp = self.peer.get_clock().now().to_msg()
        set_pose(seed.pose, self.initial_x, self.initial_y, self.initial_yaw)
        self.seed_pub.publish(seed)
        self.spin_until(lambda: self.pose is not None
                        and not self.navigator.input_watchdog.stale_inputs(time.monotonic()))
        self.publish_route(self.make_route())
        self.spin_until(lambda: self.state is not None and self.state.state == 'IDLE'
                        and self.state.route_version == 700)

    def start(self):
        self.initialize()
        self.manual_pub.publish(Bool(data=True))
        self.spin_until(lambda: self.state.state == 'ALIGNING_STOP')

    def close(self):
        if self.rows:
            path = self.out_dir / (self.label + '_observations.csv')
            with path.open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
                writer.writeheader()
                writer.writerows(self.rows)
        if self.executor:
            self.executor.shutdown(timeout_sec=2.0)
        for node in (self.follower, self.navigator, self.simulator, self.peer):
            if node:
                if self.executor:
                    self.executor.remove_node(node)
                if node is self.follower:
                    node.advice_client.destroy()
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_case(out_dir, label, initial_yaw_deg, stop_yaw_deg, distance, signal_stop):
    stack = SimulationStack(out_dir, initial_yaw_deg, stop_yaw_deg,
                            distance, signal_stop, label)
    try:
        stack.start()
        alignment_start = time.monotonic() - stack.started
        start_xy = (stack.pose.position.x, stack.pose.position.y)
        stack.signal_pub.publish(Int32(data=1))
        stack.manual_pub.publish(Bool(data=True))
        stack.spin_until(lambda: stack.state.state == 'WAITING_STOP', 15.0)
        alignment_end = time.monotonic() - stack.started
        first_error = abs(angle_error(stack.stop_yaw, quaternion_to_yaw(stack.pose.orientation)))
        assert first_error <= .11
        stack.spin_for(.4)
        assert stack.state.active_waypoint_index == 0 and stack.state.state == 'WAITING_STOP'
        assert stack.recog_flag == int(signal_stop)
        assert stack.navigation.commanded_linear_x == stack.navigation.commanded_angular_z == 0.0
        drift_error = None
        if signal_stop and label == 'E07':
            stack.glitch_pub.publish(Bool(data=True))
            stack.spin_until(lambda: stack.state.state == 'ALIGNING_STOP', 5.0)
            stack.signal_pub.publish(Int32(data=1))
            stack.spin_until(lambda: stack.recog_flag == 0)
            stack.spin_until(lambda: stack.state.state == 'WAITING_STOP', 15.0)
            drift_error = abs(angle_error(stack.stop_yaw, quaternion_to_yaw(stack.pose.orientation)))
            assert drift_error <= .11
            stack.spin_for(.4)
            assert stack.state.active_waypoint_index == 0
        elif not signal_stop:
            stack.signal_pub.publish(Int32(data=1))
            stack.spin_for(.3)
            assert stack.state.state == 'WAITING_STOP'

        alignment_commands = [message for _, message in stack.nav_samples
                              if message.state == 'aligning_stop']
        assert alignment_commands and all(m.commanded_linear_x == 0.0 for m in alignment_commands)
        if initial_yaw_deg != stop_yaw_deg:
            assert any(abs(m.commanded_angular_z) > .01 for m in alignment_commands)
        during = [pose for seconds, pose in stack.pose_samples
                  if alignment_start + .15 <= seconds <= alignment_end]
        assert during
        settled_xy = (during[0].position.x, during[0].position.y)
        max_drift = max(math.hypot(p.position.x - settled_xy[0], p.position.y - settled_xy[1])
                        for p in during)
        assert max_drift < 1e-6
        transition_motion = math.hypot(settled_xy[0] - start_xy[0], settled_xy[1] - start_xy[1])
        approach_speed = None
        if initial_yaw_deg == stop_yaw_deg:
            moving = [row for row in stack.rows if row['event'] == 'odom'
                      and row['seconds'] <= alignment_end and abs(row['v_odom']) >= .05]
            assert moving, 'yaw一致ケースは実際に接近速度を出してから到達させる必要がある'
            approach_speed = max(abs(row['v_odom']) for row in moving)
            assert alignment_end - moving[-1]['seconds'] >= 1.9
        assert all(msg.active_waypoint_index == 0 for _, msg in stack.state_samples)

        if signal_stop:
            stack.signal_pub.publish(Int32(data=1))
        else:
            stack.manual_pub.publish(Bool(data=True))
        stack.spin_until(lambda: stack.state.state == 'RUNNING'
                        and stack.state.active_waypoint_index == 1)
        stack.spin_until(lambda: stack.navigation.commanded_linear_x > 0.0)
        return dict(label=label, initial_yaw_deg=initial_yaw_deg, target_yaw_deg=stop_yaw_deg,
                    alignment_duration_sec=alignment_end - alignment_start,
                    first_wait_error_deg=math.degrees(first_error),
                    drift_wait_error_deg=math.degrees(drift_error) if drift_error is not None else None,
                    alignment_command_count=len(alignment_commands),
                    maximum_alignment_linear_command_mps=max(abs(m.commanded_linear_x) for m in alignment_commands),
                    maximum_alignment_position_change_m=max_drift,
                    alignment_transition_motion_m=transition_motion,
                    approach_speed_mps=approach_speed,
                    passed=True, namespace=stack.namespace)
    finally:
        stack.close()


def worker(out_dir):
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_DOMAIN_ID') == '187'
    assert os.readlink('/proc/self/ns/net') != os.environ['STOP_TEST_PARENT_NETNS']
    assert os.readlink('/proc/self/ns/ipc') != os.environ['STOP_TEST_PARENT_IPCNS']
    (Path(out_dir) / 'heading_simulation_summary.json').unlink(missing_ok=True)
    random.seed(7)
    results = []
    for case in [('E07', 31.552, 2.593, .577255, True),
                 ('E06', -74.0, 100.0, .534, False),
                 ('E07_aligned_approach', 0.0, 0.0, 1.2, True)]:
        results.append(run_case(out_dir, *case))
    summary = dict(scope='Real ROS nodes with DDS and bundled kinematic simulator; no vehicle driver.',
                   limitations='No inertia, real road, camera, or obstacle geometry is simulated.',
                   ros_domain_id=187, localhost_only=True,
                   source_sha256={
                       str(path.relative_to(WORKSPACE)): hashlib.sha256(path.read_bytes()).hexdigest()
                       for path in (
                           WORKSPACE / 'src/route_follower/route_follower/follower_core.py',
                           WORKSPACE / 'src/route_follower/route_follower/route_follower_node.py',
                           WORKSPACE / 'src/robot_navigator/robot_navigator/robot_navigator_node.py',
                           WORKSPACE / 'src/robot_navigator/robot_navigator/robot_simulator_node.py',
                       )},
                   network_namespace=os.readlink('/proc/self/ns/net'),
                   ipc_namespace=os.readlink('/proc/self/ns/ipc'), cases=results)
    (Path(out_dir) / 'heading_simulation_summary.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + '\n')


def test_real_ros_stop_heading_simulation(tmp_path):
    output = Path(os.environ.get('STOP_HEADING_SIM_OUTPUT', str(tmp_path)))
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID='187', ROS_LOCALHOST_ONLY='1',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               STOP_TEST_PARENT_NETNS=os.readlink('/proc/self/ns/net'),
               STOP_TEST_PARENT_IPCNS=os.readlink('/proc/self/ns/ipc'))
    result = subprocess.run(
        ['unshare', '-Urni', 'sh', '-c',
         'ip link set lo up && exec "$@"', 'stop-heading-worker',
         sys.executable, str(Path(__file__).resolve()), '--worker', str(output)],
        cwd=WORKSPACE, env=env, capture_output=True, text=True, timeout=75.0)
    (output / 'heading_simulation_stdout.log').write_text(result.stdout)
    (output / 'heading_simulation_stderr.log').write_text(result.stderr)
    assert result.returncode == 0, result.stdout + result.stderr
    summary = json.loads((output / 'heading_simulation_summary.json').read_text())
    assert len(summary['cases']) == 3 and all(case['passed'] for case in summary['cases'])


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--worker':
        worker(Path(sys.argv[2]))
    else:
        raise SystemExit('Use pytest; direct worker execution requires isolated network/IPC namespaces.')
