"""実モデル・ROS 通信を別プロセスに隔離したサンプルの確認。"""

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import textwrap

import pytest


SAMPLE_DIR = Path(__file__).resolve().parents[1] / 'yolo_detector'


def test_real_model_5hz_headers_and_input_recovery(tmp_path):
    if not all(importlib.util.find_spec(name) for name in
               ['torch', 'cv_bridge', 'rclpy', 'vision_msgs']):
        pytest.skip('YOLOv8 sample/ROS dependencies are not available')
    if not (SAMPLE_DIR.parent / 'models/tc2026_best_yolov8.pt').is_file():
        pytest.skip('YOLOv8 signal model is not available')
    script = textwrap.dedent('''
        import importlib.util
        import json
        from pathlib import Path
        import signal
        import subprocess
        import sys
        import time
        import cv2
        from cv_bridge import CvBridge
        import numpy as np
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image
        from std_msgs.msg import Header
        from vision_msgs.msg import Detection2DArray

        sample_dir = Path(sys.argv[1])
        spec = importlib.util.spec_from_file_location('sample', sample_dir/'yolov8_5hz_sample_node.py')
        sample = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(sample)
        header = Header(frame_id='geometry_test')
        array, marked = sample.create_outputs(
            np.zeros((480, 640, 3), dtype=np.uint8),
            [[20, 40, 80, 140, 0.95, 1], [100, 160, 150, 200, 0.9, 2]],
            {0:'red', 1:'green', 2:'mid'}, header)
        d = array.detections[0]
        assert d.results[0].hypothesis.class_id == '1'
        assert abs(d.results[0].hypothesis.score-0.95) < 1e-6
        assert d.bbox.center.position.x == 50 and d.bbox.center.position.y == 90
        assert d.bbox.size_x == 60 and d.bbox.size_y == 100
        assert array.header == header and marked.shape == (480,640,3)
        assert marked[40,20].tolist() == [0,255,0]
        assert array.detections[1].results[0].hypothesis.class_id == '2'
        assert marked[160,100].tolist() == [160,160,160]

        rclpy.init()
        probe = rclpy.create_node('yolov8_sample_test_probe')
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        publisher = probe.create_publisher(Image, '/sample/test/image', 1)
        results, annotated, sent = [], [], set()
        probe.create_subscription(Detection2DArray, '/sample/test/detections',
            lambda m: results.append((time.monotonic(),m)), 1)
        probe.create_subscription(Image, '/sample/test/annotated', annotated.append, sensor_qos)
        bridge = CvBridge()
        frame = np.zeros((480,640,3), dtype=np.uint8)
        count = 0
        def publish(valid=True):
            global count
            count += 1
            message = bridge.cv2_to_imgmsg(frame, 'bgr8')
            message.header.frame_id = 'test_camera'
            message.header.stamp.sec = count
            if not valid:
                message.encoding = 'invalid_test_encoding'
            sent.add(count)
            publisher.publish(message)
        def spin_for(duration, send=False, valid=True):
            deadline = time.monotonic()+duration
            next_send = 0.0
            while time.monotonic() < deadline:
                if send and time.monotonic() >= next_send:
                    publish(valid)
                    next_send = time.monotonic()+0.1
                rclpy.spin_once(probe, timeout_sec=0.01)

        log = open(sys.argv[2], 'w')
        process = subprocess.Popen(['bash',str(sample_dir/'run_yolov8_5hz_sample.sh'),
            '--ros-args','-p','image_topic:=/sample/test/image',
            '-p','detections_topic:=/sample/test/detections',
            '-p','annotated_image_topic:=/sample/test/annotated',
            '-p','cpu_threads:=1'], stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+15
            while not results and time.monotonic() < deadline:
                spin_for(0.1, send=True)
                assert process.poll() is None, 'sample terminated during startup'
            assert results, 'No real-model output received'
            spin_for(1.0, send=True)
            steady_start = len(results)
            spin_for(4.0, send=True)
            stamps = [m.header.stamp.sec for _,m in results]
            assert len(stamps) == len(set(stamps)), 'same frame was processed repeatedly'
            assert all(m.header.frame_id == 'test_camera' and m.header.stamp.sec in sent
                       for _,m in results)
            steady = results[steady_start:]
            rate = (len(steady)-1)/(steady[-1][0]-steady[0][0])
            assert 4.3 <= rate <= 5.7, rate
            assert annotated and annotated[-1].width == 640 and annotated[-1].height == 480
            spin_for(1.2)
            stopped = len(results)
            spin_for(0.5)
            assert len(results) == stopped, 'output continued after input stopped'
            spin_for(0.5, send=True, valid=False)
            assert len(results) == stopped, 'invalid image produced an output'
            spin_for(0.7, send=True)
            assert len(results) > stopped, 'valid input did not recover'
            print(json.dumps({'rate_hz':rate,'outputs':len(results),
                              'unique_headers':True,'input_stop':True,'recovery':True}))
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            probe.destroy_node()
            rclpy.shutdown()
            log.close()
        assert process.returncode == 0, process.returncode
    ''')
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(170 + os.getpid() % 50)
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['ROS_LOG_DIR'] = str(tmp_path / 'ros')
    env['OPENBLAS_NUM_THREADS'] = '1'
    env['OMP_NUM_THREADS'] = '1'
    node_log = tmp_path / 'sample.log'
    result = subprocess.run(
        [sys.executable, '-c', script, str(SAMPLE_DIR), str(node_log)],
        env=env, capture_output=True, text=True, timeout=40,
    )
    assert result.returncode == 0, result.stdout + result.stderr + node_log.read_text()
    print(result.stdout.strip())
