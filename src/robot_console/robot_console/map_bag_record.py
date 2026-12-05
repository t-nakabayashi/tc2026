"""Record a ROS bag with the shared topic exclusions."""

import argparse
import os
import signal
import subprocess


EXCLUDED_TOPICS = (
    'Laser_map',
    'Laser_map_record',
    'sensor_viewer',
    'sensor_viewer_record',
    'cloud_registered',
    'obstacle/layer_view',
    'obstacle/layer_observation',
)


def record_command(output, max_bag_size):
    return ['ros2', 'bag', 'record', '--all-topics', '--storage', 'sqlite3',
            '--compression-mode', 'none',
            '--exclude-regex', '^/(' + '|'.join(EXCLUDED_TOPICS) + ')$',
            '--output', output,
            '--max-bag-size', str(max_bag_size), '--disable-keyboard-controls']


def _finish_recording(process):
    """保存付き停止を待ち、応答しない記録groupを最終的に回収する。"""
    if process.poll() is not None:
        return False
    for sig, timeout in ((signal.SIGINT, 15.), (signal.SIGTERM, 3.),
                         (signal.SIGKILL, None)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            # 終了確認と送信の間に終了した場合も、子をwaitで回収する。
            process.wait()
            return sig != signal.SIGINT
        try:
            process.wait(timeout=timeout)
            return sig != signal.SIGINT
        except subprocess.TimeoutExpired:
            continue
    return True


def _interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--max-bag-size', type=int, default=1024**3)
    args = parser.parse_args()
    previous_term = signal.signal(signal.SIGTERM, _interrupt)
    process = None
    result = 0
    try:
        process = subprocess.Popen(record_command(args.output, args.max_bag_size),
                                   stdin=subprocess.DEVNULL, start_new_session=True)
        process.wait()
    except KeyboardInterrupt:
        pass
    finally:
        previous_int = signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            if process is not None:
                forced = _finish_recording(process)
                result = 1 if forced or process.returncode else 0
        finally:
            signal.signal(signal.SIGINT, previous_int)
            signal.signal(signal.SIGTERM, previous_term)
    raise SystemExit(result)
