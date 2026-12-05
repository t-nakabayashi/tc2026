# -*- coding: utf-8 -*-
"""すれ違い候補の絞り込みと、AI 判定の要求・応答・報告文を扱う ROS 非依存のコア.

URG のすれ違い検知（passing_core）は、物体がロボットかどうかを区別しない。候補の通過前後の
カメラ画像を外部 CLI の AI エージェントへ渡し、ロボットかどうかとナンバーを答えさせる。
本モジュールは、選択課題Eの対象とする候補の条件、画像を選ぶ時刻、要求文、応答の解析、
報告の選択、読み上げ文を定める。
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple
import json
import math
import re

from passing_robot_detector.passing_core import (KIND_ONCOMING, KIND_OVERTAKE,
                                                 KIND_OVERTAKEN, PassingEvent)

KIND_LABELS = {
    KIND_ONCOMING: '対向（前方から来て自車の横を後方へ通過）',
    KIND_OVERTAKE: '追い越し（自車が回避して、停止または低速の物体の横を通過）',
    KIND_OVERTAKEN: '被追い越し（後方から来た物体が自車の横を前方へ通過）',
}
SIDE_LABELS = {'left': '左', 'right': '右'}
DIGIT_READINGS = {'0': 'ゼロ', '1': 'イチ', '2': 'ニー', '3': 'サン', '4': 'ヨン',
                  '5': 'ゴー', '6': 'ロク', '7': 'ナナ', '8': 'ハチ', '9': 'キュー'}
WP_LABEL_PATTERN = re.compile(r'^WP(\d+)$')


@dataclass(frozen=True)
class Judgement:
    """1 候補に対する AI の判定.

    Attributes:
        event_id (str): 候補の識別子.
        is_robot (bool): 参加ロボットまたはダミーロボットと判定したか.
        number (Optional[str]): 読み取ったナンバー. 読めない場合は None.
        confidence (float): ロボットであることの確信度 (0〜1).
        number_confidence (float): ナンバーの読み取りの確信度 (0〜1).
        note (str): 判定の根拠.
    """

    event_id: str
    is_robot: bool
    number: Optional[str]
    confidence: float
    number_confidence: float
    note: str


class SectionGate:
    """評価区間に入ったかを、route_follower の目標ウェイポイントのラベルで判定する.

    選択課題Eの区間は「往路の信号あり横断歩道を渡った以降」で、終点の規定はない。
    目標のラベルが `WP<番号>` で番号が開始番号以上になった時点で区間に入ったとし、
    以後は解除しない（ラッチ）。停止点のラベル（`E07` など）は番号を持たないため無視する。
    """

    def __init__(self, start_index: int) -> None:
        self._start_index = start_index
        self._active = False
        self._disarmed = False
        self.last_label = ''

    @property
    def active(self) -> bool:
        return self._active

    @property
    def start_index(self) -> int:
        return self._start_index

    def update(self, label: str) -> bool:
        """目標ラベルで状態を更新する. 区間へ入った更新のときだけ True を返す."""
        self.last_label = label
        match = WP_LABEL_PATTERN.match(label or '')
        if self._disarmed or self._active or match is None or int(match.group(1)) < self._start_index:
            return False
        self._active = True
        return True

    def force(self, active: bool) -> None:
        """操作者の指示で状態を変える."""
        self._active = active
        self._disarmed = not active


def is_target_event(event: PassingEvent, avoiding_side: Optional[str],
                    overtake_max_lateral_m: float) -> bool:
    """選択課題Eの対象として AI 判定へ回す候補かを判定する.

    対向と被追い越しは常に対象とする。追い越しは、自車が回避して停止または低速の物体を
    避けた場合だけ対象とする。回避中に横を通る静止物は多いため、回避方向の反対側を、
    近い横距離で通過したものに限る。

    Args:
        event (PassingEvent): すれ違いの検知.
        avoiding_side (Optional[str]): 通過時に回避中ならその方向（`left`/`right`）.
            回避中でなければ None.
        overtake_max_lateral_m (float): 追い越しを対象とする横距離の上限 [m].

    Returns:
        bool: 対象なら True.
    """
    if event.kind in (KIND_ONCOMING, KIND_OVERTAKEN):
        return True
    if event.kind != KIND_OVERTAKE or avoiding_side not in SIDE_LABELS:
        return False
    opposite = 'right' if avoiding_side == 'left' else 'left'
    return event.side == opposite and event.lateral_m <= overtake_max_lateral_m


def frame_window(kind: str) -> Tuple[float, float]:
    """画像を探す時間幅を、側方に並んだ時刻からの差で返す [s].

    前向きのカメラは真横を写さない。前方から抜けた物体は並ぶ前、被追い越しの物体は
    前方へ抜けた後に写る。
    """
    if kind == KIND_OVERTAKEN:
        return (0.3, 4.0)
    return (-6.0, -0.3)


def ready_stamp(event: PassingEvent) -> float:
    """AI 判定へ回せる時刻（画像がそろい、通過が完了した時刻）を返す [s]."""
    return max(event.confirm_stamp, event.stamp + frame_window(event.kind)[1] + 0.3)


def select_frames(candidates: Sequence[Tuple[float, Optional[float], Optional[float]]],
                  hfov_deg: float, max_frames: int = 3, min_distance_m: float = 2.0,
                  max_distance_m: float = 5.5, preferred_distance_m: float = 3.0,
                  edge_margin_deg: float = 15.0, min_spacing_sec: float = 0.4) -> List[float]:
    """AI に渡す画像の時刻を選ぶ.

    ナンバー板は 13 cm と小さく、640 px の画像では 2〜3 m まで近づかないと読みにくい。
    一方、近すぎる物体は画角の端で切れる。カメラは較正しておらず、画像上の位置は URG の
    方位より外側に出ることがあるため、画角の端から余裕を取った範囲にあり、距離が範囲内の
    画像を、距離が `preferred_distance_m` に近い順に選ぶ。近い順に選ぶと、物体が画角の端で
    切れた画像ばかりになる。条件に合う画像がなければ、追跡と対応しない画像も含めて時刻順に
    均等に選ぶ。

    Args:
        candidates (Sequence[Tuple[float, Optional[float], Optional[float]]]): 画像ごとの
            (時刻 [s], 物体の方位 [rad], 物体までの距離 [m]). 追跡と対応しない画像は
            方位と距離が None.
        hfov_deg (float): カメラの水平画角 [deg].
        max_frames (int): 選ぶ最大枚数.
        min_distance_m (float): 距離の下限 [m].
        max_distance_m (float): 距離の上限 [m].
        preferred_distance_m (float): 優先する距離 [m].
        edge_margin_deg (float): 画角の端から取る余裕 [deg].
        min_spacing_sec (float): 選ぶ画像どうしの最小時間間隔 [s].

    Returns:
        List[float]: 選んだ画像の時刻（時刻順）.
    """
    margin = math.radians(hfov_deg / 2.0 - edge_margin_deg)
    visible = sorted((abs(distance - preferred_distance_m), stamp)
                     for stamp, bearing, distance in candidates
                     if bearing is not None and distance is not None
                     and abs(bearing) < margin and min_distance_m <= distance <= max_distance_m)
    chosen: List[float] = []
    for _, stamp in visible:
        if all(abs(stamp - other) >= min_spacing_sec for other in chosen):
            chosen.append(stamp)
        if len(chosen) >= max_frames:
            break
    if not chosen and candidates:
        stamps = sorted(c[0] for c in candidates)
        step = max(1, len(stamps) // max_frames)
        chosen = stamps[::step][:max_frames]
    return sorted(chosen)


def marker_column(bearing_rad: float, image_width: int, hfov_deg: float) -> Optional[int]:
    """車体座標の方位を、画像上の横位置へ概算で変換する.

    カメラは較正していないため、水平画角と光軸が車体前方という仮定による目安である。

    Args:
        bearing_rad (float): 方位 [rad]. 左が正.
        image_width (int): 画像の幅 [px].
        hfov_deg (float): 水平画角 [deg].

    Returns:
        Optional[int]: 横位置 [px]. 画角外なら None.
    """
    half = math.radians(hfov_deg) / 2.0
    if abs(bearing_rad) >= half:
        return None
    focal = (image_width / 2.0) / math.tan(half)
    return int(round(image_width / 2.0 - focal * math.tan(bearing_rad)))


def build_prompt(events: Sequence[PassingEvent], files: Dict[str, List[Tuple[str, str]]],
                 attach_mode: bool) -> str:
    """AI エージェントへの要求文を作る.

    Args:
        events (Sequence[PassingEvent]): 判定させる候補（時刻順）.
        files (Dict[str, List[Tuple[str, str]]]): 候補ごとの (ファイル名, 説明) の列.
        attach_mode (bool): 画像を CLI の引数で添付する場合は True. False の場合は
            作業ディレクトリの画像ファイルを開いて見るよう指示する.

    Returns:
        str: 要求文.
    """
    lines = [
        'あなたは自律移動ロボットの競技会（つくばチャレンジ）で、すれ違ったロボットの番号を'
        '報告する判定補助です。自車の前方カメラの画像を見て、各候補が参加ロボット（または'
        '運営のダミーロボット）かどうかと、そのロボットのナンバーを答えてください。',
        '',
        '前提:',
        '- 候補は LiDAR で「自車の横を通過した」と検知した物体である。人、自転車、ベビーカー、'
        '車椅子、自動車、コーン、看板、柱、植栽はロボットではない。',
        '- 参加ロボットは車輪で走る機械で、幅0.7 m以下・全長1.2 m以下・高さ0.6〜1.8 m程度。'
        '多くの場合、随行者（人）が2名以上そばを歩いている。人だけの場合はロボットではない。',
        '- ナンバーは縦11 cm×横13 cmの番号板に大きく書かれた数字で、ロボットの前方を含む'
        '3か所以上、地上0.2 m以上に付いている。画像が小さいので拡大画像も確認する。',
        '- 黄色の縦線は LiDAR による候補の推定方位で、誤差のある目安である。複数のロボットが'
        '写っている場合は、黄色線付近にいて、指定の側（左/右）を通過したロボットを選ぶ。',
        '- カメラは自車の前面に付いており、自車の車体は画像に写らない。画像に写るロボットは'
        'すべて他のロボットである。',
        '- 判断に使ってよいのは指定の画像だけである。コマンドを実行しない。',
        '',
    ]
    if not attach_mode:
        lines.append('画像は作業ディレクトリにある。下記のファイルをすべて開いて確認すること。')
        lines.append('')
    lines.append('候補:')
    for event in events:
        lines.append(f'- id={event.event_id}: {KIND_LABELS.get(event.kind, event.kind)}、'
                     f'{SIDE_LABELS.get(event.side, event.side)}側、'
                     f'横距離 約{event.lateral_m:.1f} m')
        for name, description in files.get(event.event_id, []):
            lines.append(f'    - {name}: {description}')
    lines += [
        '',
        '出力は次の形式の JSON だけとし、前後に文章を付けない。すべての候補 id を含めること。',
        '{"events": [{"id": "e001", "is_robot": true, "robot_confidence": 0.9, '
        '"number": "123", "number_confidence": 0.6, "note": "短い根拠"}]}',
        '- robot_confidence は、ロボットであることの確信度（0〜1）。',
        '- number は数字の文字列。ロボットでも数字がはっきりしない場合は最も可能性の高い読みを'
        '入れ、number_confidence（0〜1）を低くする。まったく読めない場合だけ null。',
    ]
    return '\n'.join(lines)


def _extract_json(text: str) -> Optional[dict]:
    """文字列中の `events` を持つ最後の JSON オブジェクトを取り出す."""
    decoder = json.JSONDecoder()
    found = None
    for match in re.finditer(r'\{', text):
        try:
            value, _ = decoder.raw_decode(text[match.start():])
        except ValueError:
            continue
        if isinstance(value, dict) and isinstance(value.get('events'), list):
            found = value
    return found


def parse_response(text: str, event_ids: Sequence[str]) -> Dict[str, Judgement]:
    """AI の応答を候補ごとの判定へ変換する.

    形式に合わない項目は捨てる。要求していない id は無視する。

    Args:
        text (str): CLI の標準出力.
        event_ids (Sequence[str]): 要求した候補の識別子.

    Returns:
        Dict[str, Judgement]: 候補の識別子から判定への対応.
    """
    payload = _extract_json(text or '')
    if payload is None:
        return {}
    result = {}
    for item in payload['events']:
        if (not isinstance(item, dict) or item.get('id') not in event_ids
                or not isinstance(item.get('is_robot'), bool)):
            continue
        number = item.get('number')
        if number is not None:
            number = re.sub(r'\D', '', str(number)) or None
        result[item['id']] = Judgement(
            item['id'], item.get('is_robot') is True, number,
            _probability(item.get('robot_confidence', item.get('confidence'))),
            _probability(item.get('number_confidence')), str(item.get('note', ''))[:200])
    return result


def _probability(value: object) -> float:
    """0〜1 の数値へ変換する. 解釈できない値は 0 とする."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 0.0
    return min(max(number, 0.0), 1.0) if math.isfinite(number) else 0.0


def choose_report(events: Sequence[PassingEvent], judgements: Dict[str, Judgement],
                  min_confidence: float) -> Optional[Tuple[PassingEvent, Judgement]]:
    """判定済みの候補から、報告する最初のロボットを選ぶ.

    Args:
        events (Sequence[PassingEvent]): 候補.
        judgements (Dict[str, Judgement]): 判定.
        min_confidence (float): ロボットとみなす確信度の下限.

    Returns:
        Optional[Tuple[PassingEvent, Judgement]]: 側方に並んだ時刻が最も早いロボット.
    """
    robots = [(event, judgements[event.event_id]) for event in events
              if event.event_id in judgements and judgements[event.event_id].is_robot
              and judgements[event.event_id].confidence >= min_confidence]
    if not robots:
        return None
    return min(robots, key=lambda pair: pair[0].stamp)


def speech_text(number: Optional[str]) -> str:
    """報告の読み上げ文を作る. 聞き間違いを避けるため数字を 1 桁ずつ読む."""
    if not number:
        return 'ロボットとすれ違いました。ナンバーは読み取れませんでした。'
    digits = '、'.join(DIGIT_READINGS[d] for d in number if d in DIGIT_READINGS)
    return f'すれ違ったロボットのナンバーは、{digits}、です。'


PROMPT_PLACEHOLDER = '{prompt}'
IMAGES_PLACEHOLDER = '{images}'

CLASSIFICATION_INSTRUCTIONS_FILE = 'classification_instructions.txt'
CLASSIFICATION_INSTRUCTIONS = (
    'Classify the supplied passing-object images and read robot number plates. '
    'Use only the supplied images. Do not run commands, use tools, inspect files, '
    'or perform unrelated work. Return only the JSON requested by the user. '
    'Keep the note concise.\n'
).encode('utf-8')
DEFAULT_CODEX_COMMAND = (
    'codex', 'exec', '--ignore-user-config', '--ignore-rules', '--ephemeral',
    '--skip-git-repo-check', '--sandbox', 'read-only',
    '--disable', 'shell_tool', '--disable', 'multi_agent', '--disable', 'multi_agent_v2',
    '--disable', 'plugins', '--disable', 'skill_search', '--enable', 'fast_mode',
    '-c', 'service_tier="fast"', '-c', 'web_search="disabled"',
    '-c', 'model_reasoning_effort="medium"',
    '-c', 'model_instructions_file="classification_instructions.txt"',
    '--model', 'gpt-6.2-sol', IMAGES_PLACEHOLDER, '--', PROMPT_PLACEHOLDER,
)


@dataclass(frozen=True)
class CliBackend:
    """AI 判定に使う CLI の 1 つ.

    Attributes:
        name (str): ログに出す名前.
        command (Tuple[str, ...]): コマンド列. `{prompt}` を要求文、`{images}` を画像引数の
            列へ置換する.
        image_arg (str): 画像 1 枚ごとの引数の書式. `{path}` を画像の絶対パスへ置換する.
            空なら画像を引数で渡さず、作業ディレクトリの画像を開くよう要求文で指示する.
    """

    name: str
    command: Tuple[str, ...]
    image_arg: str = ''

    @property
    def attach_images(self) -> bool:
        return bool(self.image_arg)

    def build(self, prompt: str, image_paths: Sequence[str]) -> List[str]:
        """要求文と画像のパスを差し込んだコマンド列を返す."""
        command: List[str] = []
        for part in self.command:
            if part == IMAGES_PLACEHOLDER:
                if self.attach_images:
                    command += [self.image_arg.replace('{path}', path) for path in image_paths]
            elif part == PROMPT_PLACEHOLDER:
                command.append(prompt)
            else:
                command.append(part)
        return command


class BackendSelector:
    """使う CLI の順番を決める.

    設定順（主 → 予備）に試す。続けて `demote_after` 回失敗した CLI は後回しにし、次の
    要求から他の CLI を先に試す。使えない CLI でタイムアウトを毎回待つと報告が遅れるため
    である。成功すれば元の順番へ戻す。
    """

    def __init__(self, backends: Sequence[CliBackend], demote_after: int = 2) -> None:
        self._backends = list(backends)
        self._demote_after = demote_after
        self._failures = {backend.name: 0 for backend in self._backends}

    @property
    def backends(self) -> List[CliBackend]:
        return list(self._backends)

    def plan(self, attempts: int) -> List[CliBackend]:
        """1 回の判定で試す CLI の列を返す. CLI が足りなければ順番を繰り返す."""
        if not self._backends or attempts <= 0:
            return []
        ordered = sorted(self._backends, key=lambda b: (
            self._failures[b.name] >= self._demote_after, self._backends.index(b)))
        return [ordered[i % len(ordered)] for i in range(attempts)]

    def report(self, backend: CliBackend, success: bool) -> None:
        """CLI の成否を記録する."""
        self._failures[backend.name] = 0 if success else self._failures[backend.name] + 1
