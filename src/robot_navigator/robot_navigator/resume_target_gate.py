"""開始点設定後の目標受理条件。ROS通信や速度指令は扱わない。"""

from dataclasses import dataclass
from typing import Optional


@dataclass
class ResumeTargetGate:
    """同世代の開始通知と、ルート発行時刻以降の目標を待つ。"""

    pending_version: Optional[int] = None
    started_version: Optional[int] = None
    target_not_before: float = 0.0

    def hold(self, route_version: int, issued_at: float) -> None:
        self.pending_version = route_version
        self.started_version = None
        self.target_not_before = issued_at

    def update_follower(self, route_version: int, state: str) -> None:
        if (self.pending_version == route_version
                and state in {'RUNNING', 'AVOIDING', 'ALIGNING_STOP', 'OBSERVING_SIDE'}):
            self.started_version = route_version

    def accept_target(self, stamp: float) -> bool:
        if self.pending_version is None:
            return True
        if (self.started_version != self.pending_version
                or stamp < self.target_not_before):
            return False
        self.pending_version = None
        return True
