# -*- coding: utf-8 -*-
"""judge_core の候補の絞り込み・要求文・応答解析・報告文を検査する."""

from passing_robot_detector.judge_core import (BackendSelector, CliBackend, SectionGate,
                                               build_prompt, choose_report,
                                               frame_window, is_target_event, marker_column,
                                               parse_response, ready_stamp, select_frames,
                                               speech_text)
from passing_robot_detector.passing_core import (KIND_ONCOMING, KIND_OVERTAKE,
                                                 KIND_OVERTAKEN, PassingEvent)


def make_event(event_id: str = 'e001', kind: str = KIND_ONCOMING, side: str = 'left',
               lateral: float = 1.0, stamp: float = 10.0) -> PassingEvent:
    return PassingEvent(event_id, kind, 1, side, lateral, stamp, stamp + 1.0, -0.6, 0.5)


def test_section_gate_latches_after_start_index() -> None:
    gate = SectionGate(1150)
    assert not gate.update('E07')
    assert not gate.update('WP1149')
    assert gate.update('WP1150')
    assert gate.active
    assert not gate.update('WP0100')
    assert gate.active


def test_disarm_persists_until_armed() -> None:
    gate = SectionGate(1150)
    assert gate.update('WP1150')
    gate.force(False)
    assert not gate.update('WP1151')
    assert not gate.active
    gate.force(True)
    assert gate.active


def test_oncoming_and_overtaken_are_always_targets() -> None:
    assert is_target_event(make_event(kind=KIND_ONCOMING), None, 1.5)
    assert is_target_event(make_event(kind=KIND_OVERTAKEN), None, 1.5)


def test_overtake_requires_avoidance_on_opposite_side() -> None:
    event = make_event(kind=KIND_OVERTAKE, side='right', lateral=1.0)
    assert not is_target_event(event, None, 1.5)
    assert not is_target_event(event, 'right', 1.5)
    assert is_target_event(event, 'left', 1.5)
    assert not is_target_event(make_event(kind=KIND_OVERTAKE, side='right', lateral=2.0),
                               'left', 1.5)


def test_frames_are_before_or_after_passing() -> None:
    assert all(offset < 0 for offset in frame_window(KIND_ONCOMING))
    assert all(offset > 0 for offset in frame_window(KIND_OVERTAKEN))
    event = make_event(kind=KIND_OVERTAKEN)
    assert ready_stamp(event) >= event.stamp + frame_window(KIND_OVERTAKEN)[1]


def test_select_frames_prefers_near_visible_object() -> None:
    candidates = [(0.0, 0.0, 6.0),     # 遠すぎる
                  (0.5, 0.05, 4.5),
                  (1.0, 0.1, 3.0),     # 優先距離に最も近い
                  (1.2, 0.1, 2.8),     # 1.0 と近すぎる時刻
                  (2.0, 0.2, 2.1),
                  (2.5, 0.9, 2.5),     # 画角の端に近すぎる
                  (3.0, None, None)]   # 追跡と対応しない
    assert select_frames(candidates, 70.0) == [0.5, 1.0, 2.0]
    assert select_frames(candidates, 70.0, max_frames=1) == [1.0]


def test_select_frames_falls_back_to_spread_frames() -> None:
    candidates = [(float(t), None, None) for t in range(9)]
    assert select_frames(candidates, 70.0) == [0.0, 3.0, 6.0]
    assert select_frames([], 70.0) == []


def test_marker_column_left_is_left_of_center() -> None:
    assert marker_column(0.0, 640, 70.0) == 320
    assert marker_column(0.3, 640, 70.0) < 320
    assert marker_column(-0.3, 640, 70.0) > 320
    assert marker_column(1.2, 640, 70.0) is None


def test_prompt_lists_events_and_files() -> None:
    event = make_event()
    prompt = build_prompt([event], {'e001': [('e001_-2.0s.jpg', '通過前')]}, False)
    assert 'id=e001' in prompt
    assert 'e001_-2.0s.jpg' in prompt
    assert '作業ディレクトリ' in prompt
    assert '作業ディレクトリ' not in build_prompt([event], {}, True)


def test_parse_response_with_surrounding_text() -> None:
    text = ('確認しました。\n{"events": [{"id": "e001", "is_robot": true, "number": "0 65",'
            ' "robot_confidence": 0.9, "number_confidence": 0.4, "note": "番号板"},'
            ' {"id": "e999", "is_robot": true}]}')
    result = parse_response(text, ['e001', 'e002'])
    assert list(result) == ['e001']
    assert result['e001'].number == '065'
    assert result['e001'].confidence == 0.9
    assert result['e001'].number_confidence == 0.4


def test_parse_response_rejects_invalid() -> None:
    assert parse_response('ロボットは見えません', ['e001']) == {}
    result = parse_response('{"events": [{"id": "e001", "is_robot": "yes", '
                            '"confidence": "high"}]}', ['e001'])
    assert result == {}


def test_choose_report_picks_earliest_confident_robot() -> None:
    early, late = make_event('e001', stamp=5.0), make_event('e002', stamp=9.0)
    judgements = parse_response(
        '{"events": [{"id": "e001", "is_robot": true, "number": "12", "confidence": 0.3},'
        ' {"id": "e002", "is_robot": true, "number": "34", "confidence": 0.8}]}',
        ['e001', 'e002'])
    assert choose_report([late, early], judgements, 0.5)[0] is late
    assert choose_report([late, early], judgements, 0.2)[0] is early
    assert choose_report([early], {}, 0.5) is None


def test_speech_reads_digits_one_by_one() -> None:
    assert speech_text('065') == 'すれ違ったロボットのナンバーは、ゼロ、ロク、ゴー、です。'
    assert '読み取れません' in speech_text(None)


CODEX = CliBackend('primary:codex', ('codex', 'exec', '{prompt}', '{images}'), '--image={path}')
CLAUDE = CliBackend('fallback:claude', ('claude', '-p', '{prompt}', '--allowedTools', 'Read'))


def test_backend_build_inserts_prompt_and_images() -> None:
    assert CODEX.build('要求', ['/w/a.jpg', '/w/b.jpg']) == [
        'codex', 'exec', '要求', '--image=/w/a.jpg', '--image=/w/b.jpg']
    # 画像引数の書式が空なら画像を引数で渡さない。
    assert CLAUDE.build('要求', ['/w/a.jpg']) == ['claude', '-p', '要求', '--allowedTools', 'Read']
    assert CODEX.attach_images and not CLAUDE.attach_images


def test_selector_tries_primary_then_fallback() -> None:
    selector = BackendSelector([CODEX, CLAUDE])
    assert selector.plan(2) == [CODEX, CLAUDE]
    assert selector.plan(3) == [CODEX, CLAUDE, CODEX]
    assert selector.plan(0) == []


def test_selector_demotes_repeatedly_failing_backend() -> None:
    selector = BackendSelector([CODEX, CLAUDE], demote_after=2)
    selector.report(CODEX, False)
    assert selector.plan(2)[0] is CODEX
    selector.report(CODEX, False)
    assert selector.plan(2) == [CLAUDE, CODEX]
    selector.report(CODEX, True)
    assert selector.plan(2) == [CODEX, CLAUDE]


def test_selector_with_single_backend_retries_it() -> None:
    assert BackendSelector([CLAUDE]).plan(2) == [CLAUDE, CLAUDE]
    assert BackendSelector([]).plan(2) == []


def test_launch_yaml_and_direct_node_use_the_same_cli_defaults():
    from pathlib import Path
    import yaml
    from passing_robot_detector.judge_core import DEFAULT_CODEX_COMMAND
    path = Path(__file__).parents[1] / 'params/default.yaml'
    params = yaml.safe_load(path.read_text())['passing_robot_detector']['ros__parameters']
    assert params['cli_command'] == list(DEFAULT_CODEX_COMMAND)
