#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""記録した bag に passing_core を適用し、検知したすれ違いを一覧する.

ノードと同じ判定を ROS ノードを起動せずに確認するための補助スクリプトである。
`/scan` と `/ypspur_ros/odom` を使い、記録されていれば `/follower_state` の目標ラベルと
`/avoidance_status` の回避中かどうかを併記する。区間判定と回避条件による絞り込みは
行わず、すべての検知を出力する。

使い方:
    python3 src/passing_robot_detector/tools/evaluate_bag.py <bag_dir> [--start S] [--end S]
"""

from pathlib import Path
import argparse
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from passing_robot_detector.passing_core import (  # noqa: E402
    DetectorConfig, PassingDetector, scan_to_body_points, segment_points)

AVOIDING_PHASES = ('selected', 'active')


def main() -> None:
    """コマンドライン引数の bag を読み、検知結果を表示する."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('--start', type=float, default=0.0, help='bag 先頭からの開始秒')
    parser.add_argument('--end', type=float, default=math.inf, help='bag 先頭からの終了秒')
    args = parser.parse_args()

    topics = ['/scan', '/ypspur_ros/odom', '/follower_state', '/avoidance_status']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    follower_cls = avoidance_cls = None
    if '/follower_state' in types or '/avoidance_status' in types:
        from tc_route_msgs.msg import AvoidanceStatus, FollowerState
        follower_cls, avoidance_cls = FollowerState, AvoidanceStatus

    detector = PassingDetector(DetectorConfig())
    pose = None
    label = '-'
    avoiding_until = -math.inf
    origin = None
    print('t_rel   kind       side  lat[m] v_obj[m/s] width[m] label     avoiding')
    while reader.has_next():
        topic, data, stamp_ns = reader.read_next()
        stamp = stamp_ns * 1e-9
        if origin is None:
            origin = stamp
        rel = stamp - origin
        if rel < args.start:
            continue
        if rel > args.end:
            break
        if topic == '/ypspur_ros/odom':
            msg = deserialize_message(data, Odometry)
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        elif topic == '/follower_state' and follower_cls is not None:
            label = deserialize_message(data, follower_cls).active_waypoint_label or '-'
        elif topic == '/avoidance_status' and avoidance_cls is not None:
            if deserialize_message(data, avoidance_cls).phase in AVOIDING_PHASES:
                avoiding_until = stamp + 10.0
        elif topic == '/scan' and pose is not None:
            msg = deserialize_message(data, LaserScan)
            x, y, r = scan_to_body_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                          detector.config)
            for event in detector.update(stamp, segment_points(x, y, r, detector.config),
                                         pose):
                print(f'{event.stamp - origin:7.1f} {event.kind:10s} {event.side:5s} '
                      f'{event.lateral_m:5.2f} {event.object_speed_mps:+6.2f} '
                      f'{event.width_m:6.2f}   {label:9s} {stamp <= avoiding_until}')


if __name__ == '__main__':
    main()
