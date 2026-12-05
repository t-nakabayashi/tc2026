"""課題Aの通路単位の封鎖検知と再計画待ち。"""
import math
from types import SimpleNamespace

from route_follower.follower_core import FollowerCore, FollowerStatus, Pose, Route, Waypoint
from route_follower.recovery_core import RecoveryScan


class Aisle:
    def __init__(self, monkeypatch):
        self.now = 1.
        monkeypatch.setattr('time.time', lambda: self.now)
        self.core = FollowerCore(SimpleNamespace(info=lambda *_: None))
        self.core.use_ai_advice = False
        self.pose = Pose(0., 0.)
        self.ranges = (10.,) * 361
        self.wp = Waypoint('target', Pose(5., 0.), left_open=1.5, right_open=1.5,
                           task_a_edge='O10/O12')
        self.core.update_route(Route(1, [Waypoint('start', self.pose), self.wp], start_index=1))
        self.advance(3)

    def advance(self, seconds, need=.8, blocked=True):
        for _ in range(round(seconds*5)):
            self.now += .2
            self.core.update_pose(self.pose)
            self.core.update_wheel_odometry(0., 0.)
            self.core.update_hint_stat(blocked, need, need, True)
            scan = RecoveryScan((self.pose.x, self.pose.y, self.pose.yaw), self.ranges,
                                -math.pi, math.pi/180, .05, 12.)
            self.core.update_recovery_scan(scan)
            self.out = self.core.tick()


def reach_third_attempt(aisle):
    for _ in range(600):
        aisle.advance(.2)
        if aisle.core.avoid_plan_sequence == 3:
            break
    c = aisle.core
    assert c.avoid_active and c._task_a_episode.failures == 2
    assert c.reroute_request_context is None


def test_third_failure_triggers_one_replan(monkeypatch):
    aisle = Aisle(monkeypatch)
    reach_third_attempt(aisle)
    aisle.advance(25)
    c = aisle.core
    assert c.status == FollowerStatus.WAITING_REROUTE
    assert c.avoid_plan_sequence == c._task_a_episode.failures == 3
    assert c.last_stagnation_reason == 'road_blocked_task_a_three_failures'
    context = c.reroute_request_context
    c.notify_reroute_failed('unreachable')
    aisle.advance(35, blocked=False)
    assert context is not None and c.reroute_request_context == context
    assert aisle.out.target_pose is None
    c.update_route(Route(2, [Waypoint('anchor', Pose(-3., 0.), task_a_edge='return')]))
    aisle.advance(1, blocked=False)
    assert aisle.out.target_pose == Pose(-3., 0.)


def test_third_success_continues_without_replan(monkeypatch):
    aisle = Aisle(monkeypatch)
    reach_third_attempt(aisle)
    c = aisle.core
    for _ in range(2):
        aisle.pose = c.avoid_subgoals[0][1]
        aisle.advance(.2, blocked=False)
    assert not c.avoid_active and c._task_a_episode is None
    assert c.reroute_request_context is None and c.status == FollowerStatus.RUNNING


def test_normal_avoidance_can_start_without_raw_scan(monkeypatch):
    aisle = Aisle(monkeypatch)
    aisle.ranges = (math.nan,) * 361
    aisle.advance(21)
    assert aisle.core.avoid_active and aisle.core._task_a_episode.failures == 0


def test_return_with_hardware_scan_field_needs_observed_rear_corridor(monkeypatch):
    from route_follower.recovery_core import GroundGrid
    aisle = Aisle(monkeypatch)
    c = aisle.core
    scan = RecoveryScan((0., 0., 0.), (10.,) * 401, -2., .01, .05, 12.)
    chain = (aisle.pose, Pose(-2., 0.))
    c.update_recovery_scan(scan)
    assert c._task_a_path_status(chain) == 'unknown'
    c.update_ground_support(GroundGrid((-5., -5., 0.), .1, 100, 100, (0,) * 10000))
    assert c._task_a_path_status(chain) == 'clear'
    obstacle = list(scan.ranges)
    obstacle[200] = .7
    c.update_recovery_scan(RecoveryScan(scan.pose, tuple(obstacle), -2., .01, .05, 12.))
    assert c._task_a_path_status(chain) == 'blocked'
    aisle.now += .6
    c.update_recovery_scan(scan)
    assert c._task_a_path_status(chain) == 'unknown'
