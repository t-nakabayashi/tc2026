"""本番と同じ経路生成・更新要求で課題Aの封鎖を検査する。"""
import os
import subprocess
import sys
from copy import deepcopy
from pathlib import Path

import pytest
import rclpy
from tc_route_msgs.srv import GetRoute, UpdateRoute
from route_planner.route_planner import RoutePlannerNode


@pytest.mark.parametrize("offset", [0, 1])
@pytest.mark.parametrize(('edge', 'after_cp', 'possible'), [
    ('G/O2', False, False), ('O2/O3', False, False), ('O3/O4', False, False),
    ('O4/O8', False, True), ('O8/O10', False, True), ('O10/O12', False, True),
    ('O12/O13', False, True), ('O13/O11', False, False), ('O11/O10', True, True),
])
def test_replan_on_task_a_edge(edge, after_cp, possible, offset):
    subprocess.run([sys.executable, __file__, edge, str(int(after_cp)), str(int(possible)), str(offset)],
                   env=dict(os.environ, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID='209'),
                   check=True, timeout=30)


def check_replan(edge, after_cp, possible, offset):
    path = Path(__file__).resolve().parents[1] / 'routes/tsukuba2026_r008'
    rclpy.init(args=['--ros-args', '-p', f'config_yaml_path:={path}/route_config_task_a.yaml',
                     '-p', f'csv_base_dir:={path}', '-p', f'projection_config_path:={path}/projection.yaml'])
    node = RoutePlannerNode()
    try:
        initial = node.handle_get_route(GetRoute.Request(), GetRoute.Response())
        assert initial.success, initial.message
        route = initial.route
        targets = [i for i, wp in enumerate(route.waypoints) if wp.task_a_edge == edge and i > 0]
        index = targets[min(offset, len(targets) - 1)]
        assert route.waypoints[index].task_a_edge == edge
        request = UpdateRoute.Request(route_version=route.version, prev_index=index-1,
                                      current_index=index, current_wp_label=route.waypoints[index].label,
                                      prev_wp_label=route.waypoints[index-1].label)
        request.current_pose.pose = deepcopy(route.waypoints[index-1].pose)
        request.current_pose.pose.position.x += .1
        response = node.handle_update_route(request, UpdateRoute.Response())
        assert response.success == possible, response.message
        if possible:
            labels = [w.task_a_edge for w in response.route.waypoints]
            assert labels[0] == 'return'
            assert response.route.waypoints[0].pose.position.x == request.current_pose.pose.position.x
            assert edge not in labels and '/'.join(reversed(edge.split('/'))) not in labels
            assert ('O11/O13' in labels or 'O13/O11' in labels) == (not after_cp)
            assert 'WP0739' in [wp.label for wp in response.route.waypoints]
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    check_replan(sys.argv[1], bool(int(sys.argv[2])), bool(int(sys.argv[3])), int(sys.argv[4]))
