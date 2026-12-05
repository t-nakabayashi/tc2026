"""選択課題Aの同一障害物の試行と、scanで確認可能な掃引領域。"""
from dataclasses import dataclass
import math

from route_follower.recovery_core import local_point, scan_path_clear


@dataclass
class AvoidanceEpisode:
    edge: str
    start: tuple
    direction: tuple
    clearance: float
    attempts: int = 0
    failures: int = 0

    def passed(self, pose, waypoint, tolerance):
        """障害物より先で元の中心線に合流したことを現在位置から確認する。"""
        ux, uy = self.direction
        forward = (pose.x-self.start[0])*ux + (pose.y-self.start[1])*uy
        lateral = abs((pose.x-waypoint.x)*uy - (pose.y-waypoint.y)*ux)
        return forward > self.clearance and lateral <= tolerance


def path_status(poses, scan, radius, ground=None):
    """実測点との離隔不足を blocked、遮蔽・視野外を unknown とする。"""
    if scan is None or not math.isfinite(radius) or radius <= 0:
        return 'unknown'
    points = [(p.x, p.y) for p in poses]
    local = [local_point(point, scan.pose) for point in points]
    for i, distance in enumerate(scan.ranges):
        if not scan.range_min < distance <= scan.range_max:
            continue
        angle = scan.angle_min + i*scan.angle_increment
        x = scan.offset_x + distance*math.cos(angle)
        y = distance*math.sin(angle)
        for (ax, ay), (bx, by) in zip(local, local[1:]):
            dx, dy = bx-ax, by-ay
            length_sq = dx*dx + dy*dy
            t = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/length_sq)) if length_sq else 0.
            if math.hypot(x-ax-t*dx, y-ay-t*dy) <= radius:
                return 'blocked'
    # 真後ろなどscanの視野外は、MID-360で車体と離隔を含む路面を観測した場合だけ補う。
    supported = ground is not None and ground.path_supported(points)
    clear = scan_path_clear(points, scan, radius, outside_view_observed=supported, require_returns=True)
    return 'clear' if clear else 'unknown'
