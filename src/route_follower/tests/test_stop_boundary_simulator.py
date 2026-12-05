"""隔離DDSで停止境界手前への回避短縮・経路保持・前方開通時の再開を確認する。"""

from copy import deepcopy
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[3]
for package in ('route_follower', 'robot_navigator', 'route_manager'):
    sys.path.insert(0, str(WORKSPACE / 'src' / package))


def boundary_worker(out_dir):
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_DOMAIN_ID') == '188'
    assert os.readlink('/proc/self/ns/net') != os.environ['STOP_TEST_PARENT_NETNS']
    assert os.readlink('/proc/self/ns/ipc') != os.environ['STOP_TEST_PARENT_IPCNS']

    from std_msgs.msg import Bool
    from tc_route_msgs.msg import ManagerStatus, ObstacleAvoidanceHint, Route, Waypoint
    from route_manager.route_manager_node import RouteManagerNode, ros_route_to_core, VersionMM
    from test_stop_heading_simulator import SimulationStack, set_pose

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    initial_x, initial_y = 263.06475314665386, 184.48928206302125
    stop_x, stop_y = 263.25735721666166, 185.17430070051688
    stack = SimulationStack(out_dir, 69.90293360678578, 100.071975187127,
                            math.hypot(stop_x - initial_x, stop_y - initial_y), False,
                            'E06_stop_boundary')
    stack.initial_x, stack.initial_y = initial_x, initial_y
    manager = None
    statuses, observed_routes = [], []
    try:
        route = Route(version=700, start_index=1, start_waypoint_label='E06', require_manual_start=True)
        route.header.frame_id = 'map'
        previous = Waypoint(index=0, label='WP1089', has_pose_enu=True)
        set_pose(previous.pose, 262.3438847442227, 182.2128707006883, math.radians(77.81911257))
        stop = Waypoint(index=1, label='E06', has_pose_enu=True, line_stop=True,
                        left_open=.8, right_open=.6, not_skip=False)
        set_pose(stop.pose, stop_x, stop_y, stack.stop_yaw)
        after = Waypoint(index=2, label='WP1095', has_pose_enu=True)
        set_pose(after.pose, 262.5565858811629, 185.82257606176793, stack.stop_yaw)
        route.waypoints = [previous, stop, after]
        stack.make_route = lambda: route

        manager = RouteManagerNode()
        manager.timer_once.cancel()
        manager._once_done = True
        manager.core.route_model = ros_route_to_core(route)
        manager.core.route_model.version = VersionMM.from_int(route.version)
        manager.core.current_index, manager.core.current_label = 1, 'E06'
        manager.core.fsm._state = manager.core.fsm.S_ACTIVE
        manager.core._update_current_segment_flag()
        original = deepcopy(manager.core.route_model)
        stack.executor.add_node(manager)
        stack.peer.create_subscription(ManagerStatus, 'manager_status', statuses.append, 10)
        stack.peer.create_subscription(Route, 'active_route', observed_routes.append, 10)
        hint_pub = stack.peer.create_publisher(ObstacleAvoidanceHint, 'obstacle_avoidance_hint', 10)
        front_blocked = True
        stack.follower.core.stagnation_duration_sec = .5
        stack.follower.core.max_obstacle_wait_sec = .5

        def publish_hint():
            hint = ObstacleAvoidanceHint()
            hint.header.stamp = stack.peer.get_clock().now().to_msg()
            hint.front_blocked = front_blocked
            hint.front_clearance_m = .25 if front_blocked else 10.0
            hint.left_offset_m, hint.right_offset_m = .8, .6
            hint_pub.publish(hint)

        stack.peer.create_timer(.05, publish_hint)
        stack.initialize()
        stack.spin_until(lambda: stack.follower.cli_report_stuck.service_is_ready()
                        and stack.follower.core._get_hint_snapshot()[3]
                        and stack.navigator.obstacle_distance == .25, 5.0)
        stack.spin_for(2.1)
        assert stack.follower.core._is_currently_stopped()
        follower_core = stack.follower.core
        current_stop = follower_core.get_current_waypoint()
        assert current_stop.label == 'E06'
        assert current_stop.left_open >= .79 and current_stop.right_open >= .59
        candidate_checks = {}
        for side, offset in [('L', .8), ('R', .6)]:
            goals = follower_core._avoidance_subgoal_poses(
                follower_core.current_pose, side, offset,
                follower_core.avoid_forward_clearance_m, follower_core.avoid_back_offset_m)
            crosses = follower_core._avoidance_crosses_pending_stop(
                current_stop, follower_core.current_pose, goals)
            assert crosses
            clipped = follower_core._fit_avoidance_before_pending_stop(
                current_stop, follower_core.current_pose, goals)
            assert clipped is not None
            assert not follower_core._avoidance_crosses_pending_stop(
                current_stop, follower_core.current_pose, clipped)
            candidate_checks[side] = dict(offset_m=offset, crosses_pending_stop=crosses,
                                          forward_goal_xy=[goals[1].x, goals[1].y],
                                          clipped_forward_goal_xy=[clipped[1].x,clipped[1].y])
        baseline_route_count = len(observed_routes)
        start_seconds = time.monotonic() - stack.started
        stack.manual_pub.publish(Bool(data=True))
        stack.spin_until(lambda: stack.state.state == 'RUNNING')
        stack.spin_until(lambda: stack.navigation.state == 'obstacle_stop'
                        and stack.navigator._target_guard.valid)
        stack.spin_until(lambda: stack.state.state == 'AVOIDING', 5.0)
        stack.spin_for(.3)

        states = [message.state for seconds, message in stack.state_samples if seconds >= start_seconds]
        assert 'WAITING_OBSTACLE' in states and 'AVOIDING' in states
        assert stack.state.active_waypoint_index == 1 and stack.state.active_waypoint_label == 'E06'
        assert stack.state.route_version == 700
        assert stack.follower.core.avoid_plan_sequence == 1
        assert stack.follower.core.avoid_attempt_count == 1
        assert not follower_core._avoidance_crosses_pending_stop(
            current_stop,follower_core.current_pose,tuple(p for _,p in follower_core.avoid_subgoals))
        assert manager.core.route_model == original
        assert manager.core.current_status != 'holding'
        assert not any(s.decision == 'failed' for s in statuses)
        assert len(observed_routes) == baseline_route_count
        commands = [row for row in stack.rows if row['event'] == 'command' and row['seconds'] >= start_seconds]
        assert commands
        positions = [pose for seconds, pose in stack.pose_samples if seconds >= start_seconds]
        maximum_motion = max(math.hypot(p.position.x - initial_x, p.position.y - initial_y)
                             for p in positions)
        dx,dy=stop_x-previous.pose.position.x,stop_y-previous.pose.position.y
        length=math.hypot(dx,dy)
        assert all(((p.position.x-stop_x)*dx+(p.position.y-stop_y)*dy)/length <= 1e-6
                   for p in positions)
        front_blocked = False
        clear_seconds = time.monotonic() - stack.started
        stack.spin_until(lambda: any(
            row['event'] == 'command' and row['seconds'] >= clear_seconds
            and abs(row['linear_x']) > 0.0 for row in stack.rows), 5.0)
        stack.spin_until(lambda: math.hypot(stack.pose.position.x - initial_x,
                                          stack.pose.position.y - initial_y) > .001, 5.0)
        assert stack.follower.core.route_active
        assert stack.state.route_version == 700
        assert stack.state.active_waypoint_index == 1
        assert stack.follower.core.avoid_plan_sequence == 1
        assert len(observed_routes) == baseline_route_count
        summary = dict(
            passed=True, ros_domain_id=188, localhost_only=True, namespace=stack.namespace,
            network_namespace=os.readlink('/proc/self/ns/net'),
            ipc_namespace=os.readlink('/proc/self/ns/ipc'),
            scope='Real follower, navigator, manager service and bundled simulator connected by DDS.',
            fixture='Recorded E06 approach pose and route points; synthetic blocked then clear front hint; initial wait shortened to 0.5 s.',
            limitations='Obstacle hint is injected; perception and real collision geometry are not simulated.',
            state_sequence=list(dict.fromkeys(states)),
            manager_failed=False, resumed_after_front_clear=True,
            route_version=700, route_unchanged=manager.core.route_model == original,
            route_republish_count=len(observed_routes) - baseline_route_count,
            avoidance_plan_count=stack.follower.core.avoid_plan_sequence,
            avoidance_candidates=candidate_checks,
            command_count=len(commands), maximum_linear_command_mps=max(abs(r['linear_x']) for r in commands),
            maximum_angular_command_rps=max(abs(r['angular_z']) for r in commands),
            maximum_simulated_position_change_m=maximum_motion,
            elapsed_after_start_sec=time.monotonic() - stack.started - start_seconds,
        )
        (out_dir / 'stop_boundary_simulation_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    finally:
        if manager is not None:
            stack.executor.remove_node(manager)
            manager.core.loop.call_soon_threadsafe(manager.core.loop.stop)
            manager.core._loop_thread.join(2.0)
            manager.core.loop.close()
            manager.destroy_node()
        stack.close()


def test_real_ros_stop_boundary_simulation(tmp_path):
    output = Path(os.environ.get('STOP_HEADING_SIM_OUTPUT', str(tmp_path)))
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID='188', ROS_LOCALHOST_ONLY='1',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               STOP_TEST_PARENT_NETNS=os.readlink('/proc/self/ns/net'),
               STOP_TEST_PARENT_IPCNS=os.readlink('/proc/self/ns/ipc'))
    result = subprocess.run(
        ['unshare', '-Urni', 'sh', '-c',
         'ip link set lo up && exec "$@"', 'stop-boundary-worker',
         sys.executable, str(Path(__file__).resolve()), '--worker', str(output)],
        cwd=WORKSPACE, env=env, capture_output=True, text=True, timeout=45.0)
    (output / 'stop_boundary_simulation_stdout.log').write_text(result.stdout)
    (output / 'stop_boundary_simulation_stderr.log').write_text(result.stderr)
    assert result.returncode == 0, result.stdout + result.stderr
    assert json.loads((output / 'stop_boundary_simulation_summary.json').read_text())['passed']


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--worker':
        boundary_worker(Path(sys.argv[2]))
    else:
        raise SystemExit('Use pytest; workers require isolated network/IPC namespaces.')
