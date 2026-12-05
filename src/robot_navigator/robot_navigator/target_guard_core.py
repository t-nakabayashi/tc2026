"""追従状態と目標の有効性・異常復旧を検査する。ROS通信は扱わない。"""
import math


class TargetGuard:
    """同世代のheartbeatだけを受け付け、異常後は新しい開始操作を要求する。"""

    MOVING = frozenset(('RUNNING', 'AVOIDING', 'ALIGNING_STOP', 'OBSERVING_SIDE'))
    READY = MOVING | {'IDLE', 'WAITING_STOP', 'STAGNATION_DETECTED', 'WAITING_REROUTE',
                      'WAITING_OBSTACLE'}

    def __init__(self, timeout: float = 1.0) -> None:
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('follower_timeout_secは正の有限秒数が必要')
        self.timeout = timeout
        self.route_version = None
        self.route_stamp = 0.0
        self.received = None
        self.issued = None
        self.last_target_stamp = None
        self.state = ''
        self.valid = False
        self.recovery_required = False
        self.recovery_barrier = None
        self.fault_stamp = 0.0
        self.ever_authorized = False
        self.reason = 'follower_unreceived'

    def route(self, version: int, stamp: float) -> bool:
        """新しい経路の受信で前の目標を失効させる。同じ経路の再送は保持する。"""
        if version == self.route_version:
            return False
        self.route_version, self.route_stamp = version, stamp
        # 経路更新中も受信・発行の両期限を引き継ぎ、途絶を初回待機に戻さない。
        self.last_target_stamp = None
        self.valid = False
        self.state = ''
        self.recovery_barrier = None
        self.reason = 'route_pending'
        return True

    def fault(self, reason: str, ros_now: float) -> None:
        """通信・状態異常をラッチし、受信復帰だけでの再始動を防ぐ。"""
        self.valid = False
        self.recovery_required = True
        self.recovery_barrier = None
        if math.isfinite(ros_now):
            self.fault_stamp = ros_now
        self.reason = reason

    def expire(self, now: float, ros_now: float) -> bool:
        """単調時計（模擬時はROS時計）でheartbeatの途絶を検査する。"""
        fresh = (self.received is not None and math.isfinite(now)
                 and 0 <= now - self.received < self.timeout)
        if self.issued is not None:
            fresh = (fresh and math.isfinite(ros_now)
                     and -0.2 <= ros_now - self.issued < self.timeout)
        if not fresh:
            self.valid = False
            if self.ever_authorized or self.received is not None:
                self.fault('follower_timeout', ros_now)
            elif not self.recovery_required:
                self.reason = 'follower_unreceived'
        return fresh

    def receive(self, *, version: int, state: str, issued: float, now: float,
                ros_now: float, target_valid: bool, target_stamp: float,
                manual_start_stamp: float = 0.0, inputs_ready: bool = True) -> bool:
        """状態・世代・目標を同じメッセージとして検証する。"""
        self.expire(now, ros_now)
        self.valid = False
        if self.route_version is None or version != self.route_version:
            # 別世代では受信期限も開始許可も更新しない。
            self.reason = 'follower_route_mismatch'
            return False
        if (not math.isfinite(now) or not math.isfinite(issued) or not math.isfinite(ros_now)
                or not -0.2 <= ros_now - issued < self.timeout):
            self.fault('follower_stamp_invalid', ros_now)
            return False
        if self.issued is not None and issued <= self.issued:
            self.fault('follower_out_of_order', ros_now)
            return False
        if issued < self.route_stamp:
            self.reason = 'follower_before_route'
            return False
        self.received, self.issued, self.state = now, issued, state
        if state == 'ERROR' or state not in self.READY | {'FINISHED'}:
            self.fault('follower_' + state.lower(), ros_now)
            return False
        if not inputs_ready:
            # 初回の入力待ちは走行許可にしない。走行許可後の途絶は復旧を要求する。
            # 入力が揃う前の開始操作では、復旧確認の基準時刻も確定しない。
            if self.ever_authorized:
                self.fault('input_stale', ros_now)
            else:
                self.reason = 'input_stale'
            return False
        if self.recovery_required and state in self.READY and self.recovery_barrier is None:
            self.recovery_barrier = max(self.fault_stamp, issued)
        if state not in self.MOVING:
            self.reason = 'follower_' + state.lower()
            return False
        if not target_valid or not math.isfinite(target_stamp) or target_stamp > issued:
            self.fault('follower_target_invalid', ros_now)
            return False
        if target_stamp < self.route_stamp:
            self.reason = 'target_before_route'
            return False
        if self.last_target_stamp is not None and target_stamp < self.last_target_stamp:
            self.fault('target_out_of_order', ros_now)
            return False
        if self.recovery_required:
            if (self.recovery_barrier is None or not math.isfinite(manual_start_stamp)
                    or manual_start_stamp <= self.recovery_barrier
                    or manual_start_stamp > issued or target_stamp < manual_start_stamp):
                self.reason = 'manual_resume_required'
                return False
            self.recovery_required = False
            self.recovery_barrier = None
        self.valid = True
        self.last_target_stamp = target_stamp
        self.ever_authorized = True
        self.reason = ''
        return True
