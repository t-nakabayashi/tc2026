"""回避中の経路更新で古い回避を破棄し、新経路の到達・停止条件を処理する。"""

import json
import math
from types import SimpleNamespace as NS

import pytest

from route_follower import recovery_behavior
from route_follower.follower_core import (
    AdviceDecision,
    FollowerCore,
    FollowerStatus,
    Pose,
    Route,
    Waypoint,
)


@pytest.fixture
def replacement_scene(stop_clock, monkeypatch):
    """既存の停止判定時計で、実Coreへ新鮮な位置・車輪・ヒントを渡す。"""
    monkeypatch.setattr(recovery_behavior, 'time', NS(time=lambda: stop_clock.now))
    core = FollowerCore(NS(info=lambda *_: None))
    core.use_ai_advice = True
    core.start_immediately = False
    scene = NS(core=core, pose=Pose(0., 0.))

    def step(blocked=True):
        stop_clock.now += .1
        core.update_pose(scene.pose)
        core.update_wheel_odometry(0., 0.)
        core.update_hint_stat(blocked, .8, .9, True)
        return core.tick()

    scene.step = step
    core.update_route(Route(1, [
        Waypoint('old_goal', Pose(5., 0.), left_open=2., right_open=2.),
    ], require_manual_start=True))
    step()
    core.update_control_inputs(manual_start=True)
    step()
    assert core.status == FollowerStatus.RUNNING
    for _ in range(23):
        step()
    return scene


def start_avoidance(scene, mode, phase):
    """助言応答から回避を開始し、指定した段階まで到達入力を与える。"""
    core = scene.core
    if mode == 'recovery':
        # 回復開始の前提だけを用意し、経路採用・実行は実APIを通す。
        core.recovery_enabled = True
        core._recovery_failures = core.recovery_failure_threshold
        scene.step()
    request = core.take_advice_request()
    assert request is not None
    if mode == 'recovery':
        assert request.purpose == 'recovery'
        decision = AdviceDecision(recovery_plan_json=json.dumps({
            'waypoints': [{'x': 1., 'y': 1.}],
            'rejoin_index': 0,
            'rationale': 'route replacement lifecycle',
        }))
    else:
        assert request.purpose == 'classify'
        decision = AdviceDecision(action='avoid', obstacle_class='fixed', confidence=.9)
    assert core.submit_advice(decision, context=request.context)
    scene.step()
    assert core.status == FollowerStatus.AVOIDING
    assert core.avoid_active and len(core.avoid_subgoals) == 2
    assert core._recovery_active == (mode == 'recovery')
    if phase == 'forward':
        scene.pose = core.avoid_subgoals[0][1]
        scene.step()
        assert core.status == FollowerStatus.AVOIDING
        assert len(core.avoid_subgoals) == 1
    return request.context


@pytest.mark.parametrize('mode', ['local', 'recovery'])
@pytest.mark.parametrize('phase', ['shift', 'forward'])
@pytest.mark.parametrize('waypoint_kind', ['ordinary', 'line_stop', 'signal_stop'])
@pytest.mark.parametrize('require_manual_start', [False, True], ids=['automatic', 'manual'])
def test_route_replacement_handles_arrival_and_preserves_start_and_stop_rules(
        replacement_scene, mode, phase, waypoint_kind, require_manual_start):
    scene = replacement_scene
    core = scene.core
    old_context = start_avoidance(scene, mode, phase)
    is_stop = waypoint_kind != 'ordinary'
    scene.pose = Pose(2., 0.)
    first = Waypoint(
        'replacement', Pose(2., 0., math.pi / 2 if is_stop else 0.),
        line_stop=waypoint_kind == 'line_stop',
        signal_stop=waypoint_kind == 'signal_stop',
    )
    next_waypoint = Waypoint('next', Pose(4., 0.))
    replacement = Route(2, [first, next_waypoint],
                        require_manual_start=require_manual_start)
    if require_manual_start:
        # 経路適用前の開始入力は、新経路への開始許可として持ち越さない。
        core.update_control_inputs(manual_start=True)
    core.update_route(replacement)
    output = scene.step(blocked=False)

    assert core.route_version == replacement.version
    assert not core.avoid_active and not core.avoid_subgoals
    assert not core._recovery_active and not core._recovery_required
    assert not core._recovery_plan
    assert not core.submit_advice(AdviceDecision(action='avoid'), context=old_context)

    if require_manual_start:
        assert core.status == FollowerStatus.IDLE
        assert output.target_pose is None and core.index == 0
        for _ in range(5):
            assert scene.step(blocked=False).target_pose is None
            assert core.status == FollowerStatus.IDLE and core.index == 0
        core.update_control_inputs(manual_start=True)
        output = scene.step(blocked=False)
        assert core.status == FollowerStatus.RUNNING
        assert output.target_pose == first.pose

    output = scene.step(blocked=False)
    if not is_stop:
        assert core.status == FollowerStatus.RUNNING
        assert core.index == 1
        assert output.target_pose == next_waypoint.pose
        return

    # 到達した停止点は次点へ飛ばさず、登録方位への旋回と解除待機を行う。
    assert core.status == FollowerStatus.ALIGNING_STOP
    assert core.index == 0
    assert output.target_pose.x == scene.pose.x
    assert output.target_pose.y == scene.pose.y
    assert output.target_pose.yaw == pytest.approx(first.pose.yaw)
    scene.pose = Pose(2., 0., first.pose.yaw)
    scene.step(blocked=False)
    assert core.status == FollowerStatus.WAITING_STOP and core.index == 0
    for _ in range(3):
        scene.step(blocked=False)
        assert core.status == FollowerStatus.WAITING_STOP and core.index == 0
    if waypoint_kind == 'line_stop':
        core.update_control_inputs(sig_recog=1)
        scene.step(blocked=False)
        assert core.status == FollowerStatus.WAITING_STOP and core.index == 0
        core.update_control_inputs(manual_start=True)
    else:
        core.update_control_inputs(sig_recog=1)
    output = scene.step(blocked=False)
    assert core.status == FollowerStatus.RUNNING and core.index == 1
    assert output.target_pose == next_waypoint.pose
