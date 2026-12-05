"""A失敗時の出口復帰について、画面と操作受付で同じ条件を使う。"""
import math
from datetime import datetime, timezone

from .nearby_waypoints import waypoint_by_index


def follower_is_current(snapshot):
    follower = snapshot.follower_state
    return (follower.updated_at is not None
            and 0 <= (datetime.now(timezone.utc) - follower.updated_at).total_seconds() <= 1.
            and follower.route_version == snapshot.route_state.route_version)


def recovery_target(snapshot):
    """固定の出口を解決する。番号を利用者に選択させない。"""
    status = snapshot.task_a_recovery
    if (not status.get('enabled') or not status.get('available')
            or status.get('recovery_state') == 'waiting_for_stop'):
        return None
    index = status.get('exit_index')
    if (type(index) is not int or status.get('route_version') != snapshot.route_state.route_version
            or not follower_is_current(snapshot)):
        return None
    target = waypoint_by_index(snapshot.route_state, snapshot.localization_state, index)
    if (target is None or not math.isfinite(target.distance_m)
            or snapshot.route_state.waypoints[index].label != status.get('exit_label')):
        return None
    return target


def recovery_start_blocked(snapshot):
    request = snapshot.task_a_resume
    status = snapshot.task_a_recovery
    if status.get('recovery_state') in ('waiting_for_stop', 'unconfirmed'):
        return True
    if request.get('pending'):
        return True
    if request.get('acknowledged'):
        return False
    if not request.get('success') and not request.get('uncertain'):
        return False
    version = request.get('version') if request.get('success') else status.get('route_version')
    follower = snapshot.follower_state
    return not (status.get('outcome') == 'failed'
                and status.get('recovery_state') == 'ready'
                and status.get('route_version') == version
                and snapshot.route_state.route_version == version
                and snapshot.route_state.geometry_version == version
                and follower_is_current(snapshot)
                and follower.state == 'IDLE'
                and follower.active_waypoint_index == request.get('index'))
