# -*- coding: utf-8 -*-
"""URG の LaserScan から「すれ違い」を検知する ROS 非依存のコア.

選択課題Eの「すれ違い」は、自車の側方を他の物体が通過し、前後の位置関係が入れ替わる
ことである。URG は車体に遮られて前方 ±約80° しか見えず、真横と後方を観測できない。
そこで入れ替わりを次の 2 つの形で推定する。

- 前方から接近し、視野の側端で見えなくなった（対向・追い越し）。消えた時点でも
  自車に対して後ろ向きに動いていれば、側方を通過して後方へ抜けたとみなす。
- 視野の側端に現れ、前方へ抜けていった（被追い越し）。

物体は scan をクラスタに分け、odom 座標で追跡する。odom 座標で追跡するのは、自車の
移動・旋回による見かけの動きと、物体自身の動きを分けるためである。物体がロボットか
どうかは本モジュールでは判定しない（画像を見る AI が判定する）。
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple
import math

import numpy as np

KIND_ONCOMING = 'oncoming'
KIND_OVERTAKE = 'overtake'
KIND_OVERTAKEN = 'overtaken'


@dataclass(frozen=True)
class DetectorConfig:
    """すれ違い検知の設定.

    Attributes:
        laser_x_m (float): base_link から見た URG の前方位置 [m].
        laser_y_m (float): base_link から見た URG の左方位置 [m].
        laser_yaw_rad (float): base_link から見た URG のヨー角 [rad].
        min_range_m (float): これより近い点を捨てる [m]. 車体による遮蔽点を除く.
        max_range_m (float): これより遠い点を捨てる [m].
        segment_gap_m (float): 隣接点をクラスタに含める距離の基準値 [m].
        segment_gap_per_m (float): 距離 1 m あたりに加える許容距離 [m].
        min_segment_points (int): クラスタとして扱う最小点数.
        max_segment_width_m (float): これより長いクラスタ（壁・植込み）を捨てる [m].
        roi_x_min_m (float): 追跡対象とする前後位置の下限（車体座標）[m].
        roi_x_max_m (float): 追跡対象とする前後位置の上限（車体座標）[m].
        roi_abs_y_max_m (float): 追跡対象とする左右位置の絶対値の上限 [m].
        association_gate_m (float): 前回位置と対応付ける距離の上限 [m].
        max_missed_sec (float): 観測が途切れてから追跡を終える時間 [s].
        fov_edge_deg (float): これより外側の方位を視野の側端とみなす [deg].
        side_max_x_m (float): 側端での消失・出現とみなす前後位置の上限 [m].
        approach_min_x_m (float): 前方から接近したとみなすために必要な最遠の前後位置 [m].
        overtaken_min_x_m (float): 被追い越しの完了とみなす前後位置 [m].
        lateral_min_m (float): すれ違いとみなす横距離の下限 [m].
        lateral_max_m (float): すれ違いとみなす横距離の上限 [m].
        min_exit_closing_speed_mps (float): 消失時に必要な後ろ向きの相対速度 [m/s].
            並走している物体を除くための条件.
        moving_speed_mps (float): 自車進行方向の対地速度がこれ以上の大きさなら
            移動物体とみなす [m/s].
        velocity_window_sec (float): 速度を求める直近の時間幅 [s].
        min_track_observations (int): 判定に使う追跡の最小観測回数.
        pass_margin_m (float): 消失後、物体が自車の後方へこの距離抜けるまで待つ [m].
        max_confirm_delay_sec (float): 消失から通過完了までの待ち時間の上限 [s].
        history_sec (float): 追跡ごとに保持する観測の時間幅 [s].
        finished_keep_sec (float): 終了した追跡を参照用に保持する時間 [s].
    """

    laser_x_m: float = 0.075
    laser_y_m: float = 0.0
    laser_yaw_rad: float = 0.0
    min_range_m: float = 0.3
    max_range_m: float = 10.0
    segment_gap_m: float = 0.2
    segment_gap_per_m: float = 0.01
    min_segment_points: int = 3
    max_segment_width_m: float = 1.6
    roi_x_min_m: float = -1.0
    roi_x_max_m: float = 8.0
    roi_abs_y_max_m: float = 4.0
    association_gate_m: float = 0.45
    max_missed_sec: float = 0.3
    fov_edge_deg: float = 70.0
    side_max_x_m: float = 1.0
    approach_min_x_m: float = 2.0
    overtaken_min_x_m: float = 1.5
    lateral_min_m: float = 0.3
    lateral_max_m: float = 3.0
    min_exit_closing_speed_mps: float = 0.2
    moving_speed_mps: float = 0.3
    velocity_window_sec: float = 1.0
    min_track_observations: int = 8
    pass_margin_m: float = 1.0
    max_confirm_delay_sec: float = 5.0
    history_sec: float = 20.0
    finished_keep_sec: float = 30.0


@dataclass(frozen=True)
class Segment:
    """1 scan 内のクラスタ（車体座標）."""

    x: float
    y: float
    width: float


@dataclass(frozen=True)
class Observation:
    """追跡の 1 観測."""

    stamp: float
    world_x: float
    world_y: float
    body_x: float
    body_y: float
    width: float

    @property
    def bearing_rad(self) -> float:
        """車体座標の原点から見た方位 [rad]. 左が正."""
        return math.atan2(self.body_y, self.body_x)

    @property
    def distance_m(self) -> float:
        """車体座標の原点からの距離 [m]."""
        return math.hypot(self.body_x, self.body_y)


@dataclass
class Track:
    """odom 座標で追跡する物体."""

    track_id: int
    observations: List[Observation] = field(default_factory=list)
    last_seen: float = 0.0
    max_body_x: float = -math.inf
    count: int = 0
    reported: bool = False

    @property
    def first(self) -> Observation:
        return self.observations[0]

    @property
    def last(self) -> Observation:
        return self.observations[-1]


@dataclass(frozen=True)
class PassingEvent:
    """すれ違いの検知結果.

    Attributes:
        event_id (str): 検知の識別子.
        kind (str): `oncoming`（対向）、`overtake`（追い越し）、`overtaken`（被追い越し）.
        track_id (int): 対応する追跡の番号.
        side (str): 通過した側. `left` または `right`.
        lateral_m (float): 側方を通過した時の横距離の絶対値 [m].
        stamp (float): 物体が自車の側方に並んだ時刻 [s]. 前方から抜けた場合は
            初めて視野の側端に達した時刻、被追い越しは側端に現れた時刻とする.
            通過前後の画像はこの時刻を基準に選ぶ.
        confirm_stamp (float): 通過が完了したとみなす時刻 [s].
        object_speed_mps (float): 自車進行方向の物体の対地速度 [m/s]. 前向きが正.
        width_m (float): クラスタ幅の中央値 [m].
    """

    event_id: str
    kind: str
    track_id: int
    side: str
    lateral_m: float
    stamp: float
    confirm_stamp: float
    object_speed_mps: float
    width_m: float


def scan_to_body_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                        config: DetectorConfig) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """LaserScan の距離列を車体座標の点へ変換する.

    Args:
        ranges (Sequence[float]): 距離列 [m].
        angle_min (float): 先頭の角度 [rad].
        angle_increment (float): 角度刻み [rad].
        config (DetectorConfig): 設定.

    Returns:
        Tuple[np.ndarray, np.ndarray, np.ndarray]: 有効点の x, y [m] と距離 [m].
    """
    values = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + angle_increment * np.arange(values.size)
    valid = (np.isfinite(values) & (values >= config.min_range_m)
             & (values <= config.max_range_m))
    values = values[valid]
    angles = angles[valid] + config.laser_yaw_rad
    x = config.laser_x_m + values * np.cos(angles)
    y = config.laser_y_m + values * np.sin(angles)
    return x, y, values


def segment_points(x: np.ndarray, y: np.ndarray, distances: np.ndarray,
                   config: DetectorConfig) -> List[Segment]:
    """角度順の点列を、隣接点の距離でクラスタに分ける.

    Args:
        x (np.ndarray): 車体座標の x [m]（角度順）.
        y (np.ndarray): 車体座標の y [m]（角度順）.
        distances (np.ndarray): センサからの距離 [m].
        config (DetectorConfig): 設定.

    Returns:
        List[Segment]: 関心領域内で幅が上限以下のクラスタ.
    """
    if x.size == 0:
        return []
    gaps = np.hypot(np.diff(x), np.diff(y))
    limits = config.segment_gap_m + config.segment_gap_per_m * distances[1:]
    breaks = np.where(gaps > limits)[0] + 1
    segments = []
    for indices in np.split(np.arange(x.size), breaks):
        if indices.size < config.min_segment_points:
            continue
        width = math.hypot(x[indices[-1]] - x[indices[0]], y[indices[-1]] - y[indices[0]])
        if width > config.max_segment_width_m:
            continue
        cx = float(np.mean(x[indices]))
        cy = float(np.mean(y[indices]))
        if not (config.roi_x_min_m <= cx <= config.roi_x_max_m
                and abs(cy) <= config.roi_abs_y_max_m):
            continue
        segments.append(Segment(cx, cy, width))
    return segments


class PassingDetector:
    """scan ごとにクラスタを追跡し、すれ違いを検知する."""

    def __init__(self, config: DetectorConfig) -> None:
        self._config = config
        self._active: List[Track] = []
        self._finished: Dict[int, Tuple[float, Track]] = {}
        self._next_id = 0
        self._event_count = 0

    @property
    def config(self) -> DetectorConfig:
        return self._config

    @property
    def active_tracks(self) -> List[Track]:
        return list(self._active)

    def track(self, track_id: int) -> Optional[Track]:
        """追跡を番号で取得する. 終了済みでも保持期間内なら返す."""
        for track in self._active:
            if track.track_id == track_id:
                return track
        entry = self._finished.get(track_id)
        return entry[1] if entry else None

    def reset(self) -> None:
        """追跡状態をすべて破棄する."""
        self._active = []
        self._finished = {}

    def update(self, stamp: float, segments: Sequence[Segment],
               pose: Tuple[float, float, float]) -> List[PassingEvent]:
        """1 scan 分のクラスタで追跡を更新し、新たに検知したすれ違いを返す.

        Args:
            stamp (float): scan の時刻 [s].
            segments (Sequence[Segment]): 車体座標のクラスタ.
            pose (Tuple[float, float, float]): scan 時刻の自車姿勢 (x, y, yaw)（odom 座標）.

        Returns:
            List[PassingEvent]: この更新で検知したすれ違い.
        """
        px, py, yaw = pose
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        observations = [
            Observation(stamp, px + cos_yaw * s.x - sin_yaw * s.y,
                        py + sin_yaw * s.x + cos_yaw * s.y, s.x, s.y, s.width)
            for s in segments]
        self._associate(stamp, observations)

        events: List[PassingEvent] = []
        still_active = []
        for track in self._active:
            if stamp - track.last_seen > self._config.max_missed_sec:
                event = self._evaluate_exit(track, yaw)
                if event is not None:
                    events.append(event)
                self._finished[track.track_id] = (stamp, track)
                continue
            event = self._evaluate_overtaken(track, yaw)
            if event is not None:
                events.append(event)
            still_active.append(track)
        self._active = still_active
        self._finished = {key: value for key, value in self._finished.items()
                          if stamp - value[0] <= self._config.finished_keep_sec}
        return events

    def _associate(self, stamp: float, observations: List[Observation]) -> None:
        """観測を既存の追跡へ最近傍で対応付け、残りから新しい追跡を作る."""
        pairs = []
        for ti, track in enumerate(self._active):
            last = track.last
            for oi, obs in enumerate(observations):
                distance = math.hypot(obs.world_x - last.world_x, obs.world_y - last.world_y)
                if distance <= self._config.association_gate_m:
                    pairs.append((distance, ti, oi))
        pairs.sort()
        used_tracks, used_obs = set(), set()
        for _, ti, oi in pairs:
            if ti in used_tracks or oi in used_obs:
                continue
            used_tracks.add(ti)
            used_obs.add(oi)
            self._append(self._active[ti], observations[oi])
        for oi, obs in enumerate(observations):
            if oi in used_obs:
                continue
            track = Track(self._next_id)
            self._next_id += 1
            self._append(track, obs)
            self._active.append(track)

    def _append(self, track: Track, obs: Observation) -> None:
        track.observations.append(obs)
        track.last_seen = obs.stamp
        track.count += 1
        track.max_body_x = max(track.max_body_x, obs.body_x)
        horizon = obs.stamp - self._config.history_sec
        # 先頭の観測は出現位置の判定に使うため、古くなっても残す。
        while len(track.observations) > 2 and track.observations[1].stamp < horizon:
            del track.observations[1]

    def _recent(self, track: Track) -> List[Observation]:
        """速度の算出に使う観測を返す.

        視野の側端では車体の一部だけが見え続け、位置がほとんど変わらなくなる。側端の
        観測で速度を求めると停止物と区別できないため、側端より内側の観測を優先する。
        """
        inside = [obs for obs in track.observations
                  if abs(math.degrees(obs.bearing_rad)) < self._config.fov_edge_deg]
        source = inside if len(inside) >= 3 else track.observations
        horizon = source[-1].stamp - self._config.velocity_window_sec
        recent = [obs for obs in source if obs.stamp >= horizon]
        return recent if len(recent) >= 3 else source[-3:]

    def _world_velocity(self, track: Track) -> Tuple[float, float]:
        recent = self._recent(track)
        if len(recent) < 2 or recent[-1].stamp - recent[0].stamp < 1e-3:
            return 0.0, 0.0
        t = np.array([obs.stamp for obs in recent]) - recent[0].stamp
        vx = float(np.polyfit(t, [obs.world_x for obs in recent], 1)[0])
        vy = float(np.polyfit(t, [obs.world_y for obs in recent], 1)[0])
        return vx, vy

    def _body_x_velocity(self, track: Track) -> float:
        recent = self._recent(track)
        if len(recent) < 2 or recent[-1].stamp - recent[0].stamp < 1e-3:
            return 0.0
        t = np.array([obs.stamp for obs in recent]) - recent[0].stamp
        return float(np.polyfit(t, [obs.body_x for obs in recent], 1)[0])

    def _at_side_edge(self, obs: Observation) -> bool:
        return (abs(math.degrees(obs.bearing_rad)) >= self._config.fov_edge_deg
                and obs.body_x <= self._config.side_max_x_m)

    def _lateral_ok(self, obs: Observation) -> bool:
        return self._config.lateral_min_m <= abs(obs.body_y) <= self._config.lateral_max_m

    def _speed_along(self, track: Track, yaw: float) -> float:
        vx, vy = self._world_velocity(track)
        return vx * math.cos(yaw) + vy * math.sin(yaw)

    def _width(self, track: Track) -> float:
        return float(np.median([obs.width for obs in track.observations]))

    def _new_event_id(self) -> str:
        self._event_count += 1
        return f'e{self._event_count:03d}'

    def _evaluate_exit(self, track: Track, yaw: float) -> Optional[PassingEvent]:
        """追跡の終了時に、前方から側方へ抜けたかを判定する."""
        cfg = self._config
        last = track.last
        if (track.reported or track.count < cfg.min_track_observations
                or track.max_body_x < cfg.approach_min_x_m
                or not self._at_side_edge(last) or not self._lateral_ok(last)):
            return None
        closing = -self._body_x_velocity(track)
        if closing < cfg.min_exit_closing_speed_mps:
            return None
        speed = self._speed_along(track, yaw)
        kind = KIND_ONCOMING if speed <= -cfg.moving_speed_mps else KIND_OVERTAKE
        delay = min((max(last.body_x, 0.0) + cfg.pass_margin_m) / closing,
                    cfg.max_confirm_delay_sec)
        # 側端では車体の一部が見え続けることがあるため、最後の観測ではなく
        # 初めて側端に達した観測を、側方に並んだ時刻とする。
        edge = next((obs for obs in track.observations if self._at_side_edge(obs)), last)
        track.reported = True
        return PassingEvent(self._new_event_id(), kind, track.track_id,
                            'left' if last.body_y > 0 else 'right', abs(last.body_y),
                            edge.stamp, last.stamp + delay, speed, self._width(track))

    def _evaluate_overtaken(self, track: Track, yaw: float) -> Optional[PassingEvent]:
        """側端に現れた物体が前方へ抜けたかを判定する."""
        cfg = self._config
        first, last = track.first, track.last
        if (track.reported or track.count < cfg.min_track_observations
                or not self._at_side_edge(first) or not self._lateral_ok(first)
                or last.body_x < cfg.overtaken_min_x_m):
            return None
        speed = self._speed_along(track, yaw)
        if speed < cfg.moving_speed_mps:
            return None
        track.reported = True
        return PassingEvent(self._new_event_id(), KIND_OVERTAKEN, track.track_id,
                            'left' if first.body_y > 0 else 'right', abs(first.body_y),
                            first.stamp, last.stamp, speed, self._width(track))
