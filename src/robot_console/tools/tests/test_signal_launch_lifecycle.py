"""GUIの起動管理から信号ノードだけを実行し、有効化と終了を確認する。"""
import os
import socket
import time

import pytest


def test_signal_launch_runtime_flag_and_shutdown(tmp_path, monkeypatch):
    assert {name for _, name in socket.if_nameindex()} == {'lo'}, 'private network namespace required'
    rclpy = pytest.importorskip('rclpy')
    from rclpy.context import Context
    from rclpy.parameter_client import AsyncParameterClient
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import Image
    from std_msgs.msg import Int32
    from robot_console.core.launch_manager import LaunchManager
    from robot_console.core.launch_profile import LaunchProfile
    from robot_console.utils import NodeLaunchStatus
    monkeypatch.setenv('ROS_DOMAIN_ID', '194')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros'))
    context = Context()
    rclpy.init(context=context)
    probe = rclpy.create_node('signal_launch_lifecycle_probe', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    image_pub = probe.create_publisher(Image, '/test_signal/image', 10)
    flag_pub = probe.create_publisher(Int32, '/recog_flag', 10)
    decisions = []
    probe.create_subscription(Int32, '/sig_recog', lambda msg: decisions.append(msg.data), 10)
    states = []
    manager = LaunchManager(lambda *args: states.append(args), lambda *args: None,
                            log_directory=tmp_path/'logs')
    profile = LaunchProfile('signal_test', 'test', 'signal', 'traffic_signal_recognizer',
                            'traffic_signal_perception.launch.py')
    def spin(duration, enabled=None):
        deadline = time.monotonic()+duration
        next_frame = 0
        while time.monotonic() < deadline:
            if enabled is not None and time.monotonic() >= next_frame:
                image = Image(height=480, width=640, encoding='bgr8', step=640*3,
                              data=bytes(480*640*3))
                image.header.frame_id = 'test_camera'
                image_pub.publish(image)
                flag_pub.publish(Int32(data=enabled))
                next_frame = time.monotonic()+0.2
            executor.spin_once(timeout_sec=0.01)
    try:
        manager.launch(profile, overrides={'image_topic':'/test_signal/image'})
        process = manager._processes[profile.profile_id]
        client = AsyncParameterClient(probe, '/yolo_detector_traffic_signal')
        deadline = time.monotonic()+20
        while not client.services_are_ready() and time.monotonic() < deadline:
            spin(0.1)
        assert client.services_are_ready(), manager.get_latest_log_path(profile.profile_id)
        future = client.get_parameters(['native_resolution', 'model_path', 'enabled_topic'])
        while not future.done() and time.monotonic() < deadline:
            spin(0.05)
        values = future.result().values
        assert values[0].bool_value
        assert values[1].string_value.endswith('tc2026_best_yolov8.pt')
        assert values[2].string_value == '/recog_flag'
        spin(0.7, enabled=0)
        assert decisions == []
        deadline = time.monotonic() + 20
        while not decisions and time.monotonic() < deadline and process.poll() is None:
            spin(0.2, enabled=1)
        assert decisions and set(decisions)=={2}
        spin(0.7, enabled=0)
        count = len(decisions)
        spin(0.5, enabled=0)
        assert len(decisions)==count
        manager.shutdown()
        assert process.poll() is not None and not manager._group_alive(process)
        assert states[-2][1] == NodeLaunchStatus.STOPPED or any(
            entry[0]=='signal_test' and entry[1]==NodeLaunchStatus.STOPPED for entry in states)
    finally:
        manager.shutdown()
        executor.shutdown()
        probe.destroy_node()
        context.shutdown()
