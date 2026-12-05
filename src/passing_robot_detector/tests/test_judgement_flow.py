"""報告までの候補の順序と、判定中の操作を検査する."""

import json
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

from avoidance_advisor.cli_core import STATUS_DONE
from passing_robot_detector.judge_core import Judgement, SectionGate
from passing_robot_detector.passing_core import KIND_ONCOMING, KIND_OVERTAKEN, PassingEvent
from passing_robot_detector.passing_robot_detector_node import PassingRobotDetectorNode


def candidate(event_id, stamp, kind=KIND_ONCOMING):
    return PassingEvent(event_id, kind, 1, 'left', 1.0, stamp, stamp + 0.5, -0.6, 0.5)


@pytest.fixture
def flow():
    node = SimpleNamespace(
        _pending=[], _ready=[], _in_flight=[], _judgements={}, _judgement_blocked=False,
        _reported=None, _invocation=None, _gate=SectionGate(1150), _max_batch=3,
        _min_confidence=0.5, _last_scan_stamp=12.0, _last_image_stamp=12.0,
        _detector=Mock(), _display=Mock(), _events_pub=Mock(), _selector=Mock(),
        _request_files={}, _request_listing={}, _backend=SimpleNamespace(name='main'),
        _plan=[SimpleNamespace(name='main'), SimpleNamespace(name='fallback')], _attempt=1,
        _collect_frames=Mock(return_value={'frames': []}), _start_request=Mock(),
        _start_attempt=Mock(), _report=Mock(), get_logger=Mock(),
    )
    node._gate.update('WP1150')
    for name in ('_tick', '_advance_judging', '_unjudged_events', '_finish_batch',
                 '_poll_invocation', '_clear_judging', '_reset_report', '_state_label'):
        setattr(node, name, MethodType(getattr(PassingRobotDetectorNode, name), node))
    return node


def response(workspace, *items):
    return Mock(finished=True, workspace=workspace, result=SimpleNamespace(
        status=STATUS_DONE, stdout=json.dumps({'events': items}), stderr='', elapsed_s=0.5))


def test_waits_for_earlier_candidate_images(flow):
    early = candidate('e001', 10.0, KIND_OVERTAKEN)
    late = candidate('e002', 11.0)
    flow._pending = [early, late]
    flow._tick()
    flow._start_request.assert_not_called()
    flow._last_scan_stamp = 15.0
    flow._tick()
    assert [item[0] for item in flow._start_request.call_args.args[0]] == [early, late]


def robot(event_id):
    return {'id': event_id, 'is_robot': True, 'robot_confidence': 0.9, 'number': '065'}


def test_retries_only_missing_candidate_before_reporting(flow, tmp_path):
    early, late = candidate('e001', 10.0), candidate('e002', 11.0)
    flow._in_flight = [(event, {'frames': []}) for event in (early, late)]
    flow._invocation = response(tmp_path, robot(late.event_id))
    flow._poll_invocation()
    flow._start_attempt.assert_called_once()
    assert flow._unjudged_events() == [early]
    flow._report.assert_not_called()
    flow._attempt = 2
    flow._invocation = response(tmp_path, robot(early.event_id))
    flow._poll_invocation()
    flow._advance_judging()
    assert flow._report.call_args.args[0] is early


def test_unresolved_earlier_candidate_blocks_later_report(flow):
    early, late = candidate('e001', 10.0), candidate('e002', 11.0)
    flow._ready = [(event, {'frames': []}) for event in (early, late)]
    flow._judgements = {early.event_id: None,
                        late.event_id: Judgement(late.event_id, True, '065', 0.9, 0.9, '')}
    flow._advance_judging()
    assert flow._state_label() == 'judgement_blocked'
    flow._report.assert_not_called()


@pytest.mark.parametrize('command', ['reset', 'disarm'])
def test_operator_command_discards_in_flight_result(flow, tmp_path, command):
    event = candidate('e001', 10.0)
    invocation = response(tmp_path, robot(event.event_id))
    flow._invocation = invocation
    flow._in_flight = [(event, {'frames': []})]
    PassingRobotDetectorNode._on_command(flow, SimpleNamespace(data=command))
    flow._tick()
    invocation.cancel.assert_called_once()
    assert flow._invocation is None
    assert not flow._in_flight
    flow._report.assert_not_called()


def test_classification_instructions_are_saved_but_not_attached_as_an_image(flow, tmp_path, monkeypatch):
    from passing_robot_detector import passing_robot_detector_node as module
    from passing_robot_detector.judge_core import (
        CLASSIFICATION_INSTRUCTIONS, CLASSIFICATION_INSTRUCTIONS_FILE,
        DEFAULT_CODEX_COMMAND, CliBackend,
    )
    event = candidate('e001', 10.0)
    flow._in_flight = [(event, {'frames': []})]
    flow._plan = [CliBackend('primary:codex', DEFAULT_CODEX_COMMAND, '--image={path}')]
    flow._attempt = 0
    flow._request_files = {'frame.jpg': b'image'}
    flow._request_listing = {event.event_id: [('frame.jpg', '通過前の画像')]}
    flow._workspace_root = tmp_path
    flow._cli_timeout = 90.0
    flow._cli_max_attempts = 2
    runner = Mock()
    factory = Mock(return_value=runner)
    monkeypatch.setattr(module, 'CliRunner', factory)
    PassingRobotDetectorNode._start_attempt(flow)
    files = runner.start.call_args.kwargs['files']
    assert files[CLASSIFICATION_INSTRUCTIONS_FILE] == CLASSIFICATION_INSTRUCTIONS
    command = factory.call_args.args[0].command
    attached = [arg for arg in command if arg.startswith('--image=')]
    assert len(attached) == 1 and attached[0].endswith('/frame.jpg')
    assert not any(CLASSIFICATION_INSTRUCTIONS_FILE in arg for arg in attached)
    assert command[-2] == '--'
