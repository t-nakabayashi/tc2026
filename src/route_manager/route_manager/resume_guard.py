"""開始点変更に使う受信鮮度・座標・距離の検証。走行指令は生成しない。"""
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional


@dataclass(frozen=True)
class ResumePolicy:
    """開始点変更の受理条件。ROSパラメータではなく、固定の運用契約。"""

    sample_timeout_sec: float = 1.0
    measurement_timeout_sec: float = 1.0
    future_tolerance_sec: float = 0.2
    max_start_distance_m: float = 100.0
    task_a_stopped_linear_mps: float = 0.03
    task_a_stopped_angular_rps: float = 0.03


class ResumeGuard:
    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        ros_clock: Optional[Callable[[], float]] = None,
        policy: ResumePolicy = ResumePolicy(),
    ) -> None:
        self.clock, self.ros_clock = clock, ros_clock
        self.policy = policy
        self._lock = threading.RLock()
        self._samples = {}
        self._receive_sequence = 0
        self._sample_sequences = {}
        self._task_a_prepare_sequence = None

    def _receive(self, name, msg):
        with self._lock:
            self._samples[name] = (self.clock(), msg)
            self._receive_sequence += 1
            self._sample_sequences[name] = self._receive_sequence

    def drive(self, msg):
        self._receive('drive', msg)

    def odom(self, msg):
        self._receive('odom', msg)

    def pose(self, msg):
        self._receive('pose', msg)

    def follower(self, msg):
        self._receive('follower', msg)

    def check(self, route, index, *, limit_distance=True):
        policy = self.policy
        with self._lock:
            now = self.clock()
            for name in ('drive', 'odom', 'pose', 'follower'):
                sample = self._samples.get(name)
                if sample is None or now - sample[0] > policy.sample_timeout_sec:
                    return f'{name} の最新状態が未受信です。自己位置・起動状態を確認してください。'
                if self.ros_clock is not None:
                    stamp = sample[1].header.stamp
                    age = self.ros_clock() - (stamp.sec + stamp.nanosec * 1e-9)
                    if (not math.isfinite(age)
                            or not -policy.future_tolerance_sec <= age <= policy.measurement_timeout_sec):
                        return f'{name} の計測時刻が古いか不正です。'
            drive = self._samples['drive'][1]
            velocity = self._samples['odom'][1].twist.twist
            if not all(math.isfinite(v) for v in (
                    drive.output_linear_x, drive.output_angular_z,
                    velocity.linear.x, velocity.linear.y, velocity.angular.z)):
                return '速度指令または車輪オドメトリに不正な値があります。'
            if drive.auto_resume_pending:
                return '自律復帰待ちです。復帰の完了または取消後に開始点を設定してください。'
            if drive.mode not in (1, 2):
                return '走行モードが不明です。起動状態を確認してください。'
            if self._samples['follower'][1].route_version != route.version.to_int():
                return '走行側のルート反映を待っています。'
            pose_msg = self._samples['pose'][1]
            if pose_msg.header.frame_id != route.frame_id:
                return '自己位置とルートの座標系が一致しません。'
            pos, wp = pose_msg.pose.pose.position, route.waypoints[index]
            distance = math.hypot(wp.pose.x - pos.x, wp.pose.y - pos.y)
            if not wp.has_pose_enu or not math.isfinite(distance):
                return '現在位置と開始点の有効な座標を確認してください。'
            if limit_distance and distance > policy.max_start_distance_m:
                return f'開始点は現在位置から{policy.max_start_distance_m:g} m以内の有効な座標を選択してください。'
            return ''

    def check_task_a_exit(self, route, index, *, require_output_stop=True):
        """退出後の再開目標と、車体の停止を確認する。"""
        with self._lock:
            reason = self.check(route, index, limit_distance=False)
            if reason:
                return reason
            policy = self.policy
            drive = self._samples['drive'][1]
            velocity = self._samples['odom'][1].twist.twist
            if (math.hypot(velocity.linear.x, velocity.linear.y) > policy.task_a_stopped_linear_mps
                    or abs(velocity.angular.z) > policy.task_a_stopped_angular_rps):
                return 'A退出後の再開準備は、車輪の停止を確認してから行ってください。'
            if require_output_stop and (
                    abs(drive.output_linear_x) > policy.task_a_stopped_linear_mps
                    or abs(drive.output_angular_z) > policy.task_a_stopped_angular_rps):
                return 'A退出後の再開準備は、速度指令の停止を確認してから行ってください。'
            return ''

    def prepare_task_a_exit(self, route, index):
        """非常停止中でも残る自律指令は、手動開始待ち経路の反映後に検査する。"""
        with self._lock:
            reason = self.check_task_a_exit(route, index, require_output_stop=False)
            if not reason:
                self._task_a_prepare_sequence = self._receive_sequence
            return reason

    def confirm_task_a_exit(self, route, index):
        """新しい経路が追従側へ反映され、走行目標と出力が破棄されたことを確認する。"""
        with self._lock:
            if (self._task_a_prepare_sequence is None or any(
                    self._sample_sequences.get(name, 0) <= self._task_a_prepare_sequence
                    for name in ('drive', 'odom'))):
                return '準備操作後の速度指令と車輪速度の更新を待っています。'
            reason = self.check_task_a_exit(route, index)
            if reason:
                return reason
            follower = self._samples['follower'][1]
            if (getattr(follower, 'state', '') != 'IDLE'
                    or getattr(follower, 'target_valid', True)
                    or getattr(follower, 'active_waypoint_index', -1) != index):
                return '退出後の開始点の反映と、追従目標の破棄を待っています。'
            return ''
