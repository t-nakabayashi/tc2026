"""開始点設定から目標受理までの世代・時刻・順序の契約。"""

import pytest

from robot_navigator.resume_target_gate import ResumeTargetGate


def test_normal_targets_do_not_require_a_start_notification():
    gate = ResumeTargetGate()
    assert gate.accept_target(0.0)
    assert gate.accept_target(10.0)


@pytest.mark.parametrize('version,state', [
    (100, 'RUNNING'), (102, 'RUNNING'), (101, 'IDLE'), (100, 'AVOIDING'),
    (101, 'FINISHED'), (101, 'ERROR'),
])
def test_only_start_capable_state_for_selected_version_can_release_target(version, state):
    gate = ResumeTargetGate()
    gate.hold(101, 10.0)
    gate.update_follower(version, state)
    assert not gate.accept_target(11.0)
    assert gate.pending_version == 101


@pytest.mark.parametrize('state', ['ALIGNING_STOP', 'AVOIDING'])
def test_selected_start_can_begin_alignment_or_avoidance(state):
    gate = ResumeTargetGate()
    gate.hold(101, 10.0)
    gate.update_follower(101, state)
    assert not gate.accept_target(9.99)
    assert gate.accept_target(10.0)


def test_target_stamp_boundary_and_notifications_in_either_order():
    gate = ResumeTargetGate()
    gate.hold(101, 10.0)
    assert not gate.accept_target(10.0)
    gate.update_follower(101, 'RUNNING')
    assert not gate.accept_target(9.999999999)
    assert gate.accept_target(10.0)
    assert gate.pending_version is None
    # 開始待ち解除後は、通常の目標受理へ戻る。
    assert gate.accept_target(9.0)


def test_new_selection_discards_previous_start_confirmation():
    gate = ResumeTargetGate()
    gate.hold(101, 10.0)
    gate.update_follower(101, 'RUNNING')
    gate.hold(102, 11.0)
    assert not gate.accept_target(12.0)
    gate.update_follower(101, 'RUNNING')
    assert not gate.accept_target(12.0)
    gate.update_follower(102, 'RUNNING')
    assert gate.accept_target(12.0)


def test_repeated_selected_route_requires_a_new_start_confirmation():
    gate = ResumeTargetGate()
    gate.hold(101, 10.0)
    gate.update_follower(101, 'RUNNING')
    assert gate.accept_target(10.0)
    gate.hold(101, 11.0)
    assert not gate.accept_target(11.0)
    gate.update_follower(101, 'RUNNING')
    assert gate.accept_target(11.0)
