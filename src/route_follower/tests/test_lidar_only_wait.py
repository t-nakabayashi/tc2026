"""AIを使わない初回20秒・候補不足も含む再試行10秒の期限を検査する。"""
import pytest

from test_obstacle_retry import Scenario
from route_follower.follower_core import FollowerStatus


def test_first_attempt_waits_twenty_seconds_after_stop_confirmation(monkeypatch):
    s=Scenario(monkeypatch,ai=False)
    confirmed=s.core._advice_stop_since
    assert confirmed is not None and s.core.status == FollowerStatus.WAITING_OBSTACLE
    assert s.core.take_advice_request() is None
    s.advance(confirmed+20.-s.now-.1)
    assert not s.core.avoid_active and s.core.avoid_attempt_count == 0
    s.advance(.2)
    assert s.core.avoid_active and s.core.avoid_attempt_count == 1
    assert s.core.take_advice_request() is None


def test_no_candidate_is_retried_every_ten_seconds_without_busy_loop(monkeypatch):
    s=Scenario(monkeypatch,ai=False)
    s.core.route.waypoints[0].left_open=s.core.route.waypoints[0].right_open=0.
    attempts=[]
    start=s.core._start_avoidance_sequence
    def record(*args,**kwargs):
        attempts.append(s.now)
        return start(*args,**kwargs)
    monkeypatch.setattr(s.core,'_start_avoidance_sequence',record)
    s.advance(s.core._advice_stop_since+20.-s.now+.01)
    assert len(attempts)==1
    for count in range(2,5):
        previous=attempts[-1]
        s.advance(previous+10.-s.now-.1)
        assert len(attempts)==count-1
        s.advance(.2)
        assert len(attempts)==count
        assert 10.-1e-6 <= attempts[-1]-previous <= 10.11
        assert s.core.status==FollowerStatus.WAITING_OBSTACLE
    assert not s.core.avoid_active and s.core.take_advice_request() is None


def test_failed_executed_avoidance_waits_ten_seconds(monkeypatch):
    s=Scenario(monkeypatch,ai=False)
    s.advance(s.core._advice_stop_since+20.-s.now+.01)
    assert s.core.avoid_active
    s.core._retry_obstacle('avoidance_failed')
    stopped=s.core._obstacle_retry_since
    s.advance(stopped+10.-s.now-.1)
    assert not s.core.avoid_active
    s.advance(.2)
    assert s.core.avoid_active and s.core.avoid_attempt_count==2


def test_stale_hint_cannot_authorize_motion_or_restart_elapsed_initial_wait(monkeypatch):
    s=Scenario(monkeypatch,ai=False)
    confirmed=s.core._advice_stop_since
    s.advance(23.,hints=False)
    assert not s.core.avoid_active
    assert s.core._advice_stop_since==confirmed
    s.advance(.1)
    assert s.core.avoid_active


def test_front_clearance_resumes_early_and_next_episode_waits_twenty_seconds(monkeypatch):
    s=Scenario(monkeypatch,ai=False)
    s.advance(5.)
    s.advance(.1,blocked=False)
    assert s.core.status==FollowerStatus.RUNNING and s.core._advice_stop_since is None
    s.advance(.1)
    confirmed=s.core._advice_stop_since
    s.advance(confirmed+20.-s.now-.1)
    assert not s.core.avoid_active
    s.advance(.2)
    assert s.core.avoid_active
