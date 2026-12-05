#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""FollowerCore（route_follower ロジック本体 / 最終版）

設計方針（本ファイル）:
  - ROS2 依存なし（純Python）
  - 周期処理 tick() は「最新の確定情報のみ」を参照して状態遷移・出力を決定
  - 非タイマー（サブスク相当）の update_* は mailbox に書き込むだけ
      - Route / Pose は最新1件の mailbox + 受け渡し用ロック（_inbox_lock）
      - Hint は Node 側で「多数決+中央値」まで統計済みとし、Core には最新値1件のみ渡す
        （Core 側は _hint_lock で最新統計値を保持・tick はスナップショット取得して使用）
  - 追従状態の変更は tick() のみが行い、車輪停止の受信履歴は専用ロックで保護する。

Phase2 必須要件（本ロジックで満たす）:
  - 滞留検知（車輪の並進・角速度と受信鮮度、連続時間しきい値あり）
  - Hintに基づく L字回避（横シフト→前進の2段階サブ目標 / deque）
  - 回避失敗時は WAITING_REROUTE へ（/report_stuck の呼出しは Node 側責務）
  - ルート差し替え時はポーズ履歴クリア＋滞留グレース期間（即誤検知防止）

I/O（Core 観点のデータ構造）
  - 入力: update_route(Route), update_pose(Pose), update_hint_stat(fb_major, med_l, med_r, enough)
  - 出力: FollowerOutput(target_pose: Pose|None, state: dict|None)

作者メモ:
  - ここでの Waypoint.pose.yaw は制御上の向きとして使う（回避サブゴール生成など）
"""

from __future__ import annotations

import math
import time
import threading
from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from typing import Deque, List, Optional, Tuple
from statistics import median
from route_follower.recovery_behavior import RecoveryBehavior
from route_follower.task_a import AvoidanceEpisode, path_status


# ============================================================
# データ構造
# ============================================================

@dataclass
class Pose:
    x: float
    y: float
    yaw: float = 0.0
    orientation_x: float | None = None
    orientation_y: float | None = None
    orientation_z: float | None = None
    orientation_w: float | None = None


@dataclass
class Waypoint:
    label: str
    pose: Pose
    line_stop: bool = False
    signal_stop: bool = False
    left_open: float = 0.0
    right_open: float = 0.0
    task_a_edge: str = ""


@dataclass
class Route:
    version: int
    waypoints: List[Waypoint]
    start_index: int = 0
    start_waypoint_label: str = ""
    require_manual_start: bool = False


@dataclass
class HintSample:
    t: float
    front_blocked: bool
    left_offset: float
    right_offset: float
    front_clearance: float = math.inf


@dataclass
class AdviceDecision:
    """AI 助言の採用結果（ROS メッセージから写した値）.

    offset_m は助言側で waypoint 開放幅と大域上限へクランプ済みだが、Core でも
    実測空き幅を含めた上限で再度クランプする。助言の経路だけで幅の保証を完結させない。
    """
    action: str = ""            # "avoid" | "wait"
    side: str = ""              # "L" | "R" | ""
    offset_m: float = 0.0
    wait_sec: float = 0.0
    is_moving: bool = False
    confidence: float = 0.0
    obstacle_class: str = ""
    request_id: str = ""
    signal_wait_queue: bool = False
    rationale: str = ''
    nearby_actor_possible: bool = False
    previous_actor_absent: bool = False
    recovery_plan_json: str = ''


@dataclass
class AdviceRequestSpec:
    """助言を要求するときに渡す条件。Node が action の goal へ写す."""
    context: Tuple[int, int, int] = (0, 0, 0)
    purpose: str = "classify"
    context_json: str = ""
    timeout_sec: float = 10.0
    waypoint_label: str = ""
    waypoint_left_open_m: float = 0.0
    waypoint_right_open_m: float = 0.0
    front_clearance_m: float = math.inf
    hint_left_offset_m: float = 0.0
    hint_right_offset_m: float = 0.0
    min_offset_m: float = 0.0
    max_offset_m: float = 0.0
    signal_queue_stop_ahead_m: float = math.inf


@dataclass
class FollowerOutput:
    """tick() の出力。target/state は必要時のみ埋める。"""
    target_pose: Optional[Pose] = None
    state: Optional[dict] = None


class FollowerStatus(Enum):
    IDLE = auto()
    RUNNING = auto()
    OBSERVING_SIDE = auto()
    ALIGNING_STOP = auto()
    WAITING_STOP = auto()
    STAGNATION_DETECTED = auto()
    AVOIDING = auto()
    WAITING_OBSTACLE = auto()
    WAITING_REROUTE = auto()
    FINISHED = auto()
    ERROR = auto()


# ============================================================
# FollowerCore
# ============================================================

class FollowerCore(RecoveryBehavior):
    """route_follower のロジック中核（ROS非依存 / スレッド安全 / tickは最新情報のみ参照）."""

    # ========================= 初期化 =========================
    def __init__(self, logger=None) -> None:
        # ロガ（Node側のlogger.info互換を渡すことを想定。未指定ならprint）
        self.log = logger.info if logger else print

        # ---- パラメータ ----
        # 追従
        self.arrival_threshold = 0.6
        self.stop_alignment_yaw_tolerance_rad = 0.10
        self.stop_alignment_linear_speed_tolerance_mps = 0.03
        self.stop_alignment_angular_speed_tolerance_rps = 0.03
        self.stop_alignment_stop_hold_sec = 2.0
        self.control_rate_hz = 20.0
        self.republish_target_hz = 1e-9

        # 滞留検知
        self.window_sec = 2.0
        self.min_speed_mps = 0.05
        self.min_angular_speed_rps = 0.10
        self.wheel_odom_timeout_sec = 0.5
        self.stagnation_duration_sec = 15.0
        # ルート適用直後の滞留グレース期間（誤検知防止）
        self.stagnation_grace_sec = 2.0

        # 回避行動（L字）
        self.avoid_min_offset_m = 0.35
        self.avoid_max_offset_m = 5.0
        self.avoid_forward_clearance_m = 2.0
        self.avoid_back_offset_m = 0.5
        self.avoidance_progress_timeout_sec = 15.0
        self.avoid_rejoin_max_waypoints = 5
        self.avoid_rejoin_max_distance_m = 15.0

        # 再経路待機
        self.reroute_timeout_sec = 30.0

        # AI 助言（既定は無効。有効化しない限り従来どおりの動作になる）
        self.use_ai_advice = False
        # 停止が継続してから問い合わせるまでの時間
        self.advice_trigger_hold_sec = 0.0
        # 滞留検知後に助言の到着を待つ上限
        self.advice_wait_limit_sec = 10.0
        # 同じ障害物への連続した問い合わせを抑える条件
        self.advice_cooldown_sec = 0.0
        self.advice_cooldown_m = 3.0
        # 呼び出し回数の上限
        self.advice_budget_per_min = 0
        self.advice_budget_total = 0
        # 通常の通過待ちと、信号待機列の再評価期限
        self.max_obstacle_wait_sec = 20.0
        self.avoidance_retry_wait_sec = 10.0
        self.signal_queue_approach_distance_m = 15.0
        self._signal_queue_following = False

        # road_blocked 起因のリルート抑制用ホールド時間
        self.road_blocked_confirmation_sec = 5.0

        # ---- 内部状態（tickのみが変更）----
        self.status = FollowerStatus.IDLE
        self.route: Optional[Route] = None
        self.index = 0
        self.current_pose: Optional[Pose] = None
        self._pose_invalid = False
        self.route_version = -1
        self.route_active: bool = False

        # 過去位置・滞留検知
        self.pose_hist: Deque[Tuple[float, Pose]] = deque()
        self.stagnation_hold_start: Optional[float] = None
        self.stagnation_grace_until: float = 0.0
        self._wheel_motion_lock = threading.Lock()
        self._wheel_stopped_since: Optional[float] = None
        self._stop_alignment_stopped_since: Optional[float] = None
        self._wheel_last_received: Optional[float] = None
        self._wheel_motion_sequence = 0

        # 回避管理
        self.avoid_active: bool = False
        self.avoid_subgoals: Deque[Tuple[str, Pose]] = deque()
        self.avoid_plan_sequence = 0
        self.avoid_selected_side = ''
        self.avoid_selected_offset_m = 0.0
        self.avoid_plan_version = 0
        self.avoid_plan_index = -1
        self.avoid_completed = False
        self.avoid_attempt_count = 0
        self._avoid_subgoal_motion_sequence = 0
        self._avoid_candidate_history = deque(maxlen=32)
        self._avoid_candidate_context = None
        self._avoid_progress_goal = None
        self._avoid_progress_best_distance = math.inf
        self._avoid_progress_since = 0.0
        self.last_applied_offset_m: float = 0.0

        # 出力キャッシュ（/active_target保険再送等に使いたい場合）
        self.last_target: Optional[Pose] = None
        self._side_observation_deadline = 0.0
        self._stop_alignment_target: Optional[Pose] = None

        # reroute待機
        self.reroute_wait_start: Optional[float] = None
        self.reroute_wait_deadline: Optional[float] = None
        self._reroute_stop_since: Optional[float] = None
        self._reroute_sequence = 0
        self.reroute_request_context: Optional[Tuple[int, int, int]] = None
        self._obstacle_retry_after_avoidance = False
        self._obstacle_retry_since = None
        self._obstacle_retry_pending = False

        # 起動時自動開始フラグ
        self.start_immediately: bool = True
        self._route_start_requires_manual = False

        # 直近の滞留理由
        self.last_stagnation_reason = ""

        # ---- AI 助言の内部状態 ----
        # 速度ゼロかつ前方遮蔽が継続し始めた時刻
        self._advice_stop_since: Optional[float] = None
        # 問い合わせ中か、および要求を出した時刻
        self._advice_inflight: bool = False
        self._advice_request_time: Optional[float] = None
        # 受領済みの助言と、その waypoint index
        self._advice_result: Optional[AdviceDecision] = None
        self._advice_result_index: int = -1
        self._advice_result_version: int = -1
        self._advice_sequence = 0
        self.advice_request_context: Optional[Tuple[int, int, int]] = None
        self._advice_failure_reason: str = ""
        self._advice_episode_done = False
        self._obstacle_observation = ('', -1.0, '')
        self._obstacle_observation_context = None
        # 呼び出しの抑制に使う履歴
        self._advice_call_times: Deque[float] = deque()
        self._advice_call_total: int = 0
        self._advice_last_call_time: Optional[float] = None
        self._advice_last_call_pose: Optional[Pose] = None
        # 層スライス由来の実測空き幅（鮮度付き）
        self._layer_left_open_m: float = 0.0
        self._layer_right_open_m: float = 0.0
        self._layer_stamp: Optional[float] = None
        self.layer_clearance_timeout_sec = 2.0
        # 待機の期限
        self.obstacle_wait_until: Optional[float] = None
        
        # ---- Control（manual_start / sig_recog / road_blocked）----
        self._ctrl_lock = threading.Lock()
        self._manual_start_mb: Optional[bool] = None
        self._sig_recog_mb: Optional[int] = None  # 1=GO, 2=NOGO, その他=未定義
        self._road_blocked_mb: Optional[bool] = None
        self._road_blocked_state: Optional[bool] = None
        self._road_blocked_since: Optional[float] = None

        # ---- 受け渡し箱（mailboxes）とロック ----
        # 非タイマー(update_*) → [inbox_lock] → mailbox へ書き込み
        # tick() 冒頭で snapshot（取り出し＆クリア）して以降は無ロックで処理
        self._inbox_lock = threading.Lock()
        self._route_mailbox: Optional[Route] = None
        self._pose_mailbox: Optional[Pose] = None

        # Hint は Node 側で統計済み最新値を update_hint_stat で受領
        self._hint_lock = threading.Lock()

        # Hint サンプルの時間窓キャッシュ（Coreで統計）
        self._hint_cache: Deque[HintSample] = deque()
        self.hint_cache_window_sec = 5.0
        self.hint_majority_true_ratio = 0.8
        self.hint_min_samples = 5

        # 統計結果（update_hintで逐次更新）
        self._hint_front_blocked_majority = False
        self._hint_front_blocked_latest = False
        self._hint_left_offset_median = 0.0
        self._hint_right_offset_median = 0.0
        self._hint_enough = False
        self._hint_front_clearance_latest = float('inf')
        self._hint_received_time: Optional[float] = None
        self.advice_hint_timeout_sec = 1.0
        self._task_a_grid_source = None
        self._task_a_grid = None
        self._task_a_episode = None
        self._task_a_closure = ''
        self._init_recovery()

    # ========================= 受け渡しAPI（非タイマー） =========================
    def update_route(self, route: Route) -> None:
        """最新ルートを mailbox に上書き。状態は変更しない（tickで適用）。"""
        if not route.waypoints:
            self.log("[FollowerCore] 空のrouteを無視します。")
            return
        with self._inbox_lock:
            self._route_mailbox = route

    def update_pose(self, pose: Pose) -> None:
        """最新ポーズを mailbox に上書き。状態は変更しない（tickで適用）。"""
        with self._inbox_lock:
            self._pose_mailbox = pose

    def update_wheel_odometry(self, linear_speed_mps: float, angular_speed_rps: float) -> None:
        """車輪速度の全サンプルを停止判定に反映する。非有限値と受信断で計測を切る。"""
        now = time.time()
        with self._wheel_motion_lock:
            previous = self._wheel_last_received
            valid = math.isfinite(linear_speed_mps) and math.isfinite(angular_speed_rps)
            if not valid:
                self._wheel_last_received = None
                self._wheel_stopped_since = None
                self._stop_alignment_stopped_since = None
                return
            self._wheel_last_received = now
            if (previous is None or not 0 <= now - previous <= self.wheel_odom_timeout_sec):
                self._wheel_stopped_since = None
                self._stop_alignment_stopped_since = None
            stopped = (abs(linear_speed_mps) < self.min_speed_mps
                       and abs(angular_speed_rps) < self.min_angular_speed_rps)
            if not stopped:
                self._wheel_stopped_since = None
                self._wheel_motion_sequence += 1
            elif self._wheel_stopped_since is None:
                self._wheel_stopped_since = now
            alignment_stopped = (
                abs(linear_speed_mps) < self.stop_alignment_linear_speed_tolerance_mps
                and abs(angular_speed_rps) < self.stop_alignment_angular_speed_tolerance_rps)
            if not alignment_stopped:
                self._stop_alignment_stopped_since = None
            elif self._stop_alignment_stopped_since is None:
                self._stop_alignment_stopped_since = now

    def update_hint_stat(self, fb_major: bool, med_l: float, med_r: float, enough: bool) -> None:
        """Hint統計の最新値をセット（Node側で統計済み）。"""
        with self._hint_lock:
            self._hint_received_time = time.time()
            self._hint_front_blocked_majority = bool(fb_major)
            self._hint_front_blocked_latest = bool(fb_major)
            self._hint_left_offset_median = float(med_l)
            self._hint_right_offset_median = float(med_r)
            self._hint_enough = bool(enough)

    # tick 内で使用するスナップショット取得（ロックは極小）
    def _get_hint_snapshot(self) -> Tuple[bool, float, float, bool]:
        with self._hint_lock:
            return (
                self._hint_front_blocked_majority,
                self._hint_left_offset_median,
                self._hint_right_offset_median,
                self._hint_enough,
            )

    def update_hint(self, hint: 'HintSample') -> None:
        """Hintサンプル受信時に逐次統計を更新（Core側で時間窓・多数決・中央値）。"""
        now = float(hint.t)
        with self._hint_lock:
            self._hint_received_time = time.time()
            # 追加
            self._hint_cache.append(hint)
            self._hint_front_blocked_latest = bool(hint.front_blocked)
            self._hint_front_clearance_latest = float(hint.front_clearance)
            # 窓外を削除
            wnd = float(self.hint_cache_window_sec)
            while self._hint_cache and (now - float(self._hint_cache[0].t)) > wnd:
                self._hint_cache.popleft()
            n = len(self._hint_cache)
            if n < int(self.hint_min_samples):
                self._hint_front_blocked_majority = False
                self._hint_left_offset_median = 0.0
                self._hint_right_offset_median = 0.0
                self._hint_enough = False
                return
            fb_vals = [1 if s.front_blocked else 0 for s in self._hint_cache]
            self._hint_front_blocked_majority = (sum(fb_vals) / n) >= float(self.hint_majority_true_ratio)
            fb_samples = [s for s in self._hint_cache if s.front_blocked]
            if fb_samples:
                self._hint_left_offset_median = float(median(s.left_offset for s in fb_samples))
                self._hint_right_offset_median = float(median(s.right_offset for s in fb_samples))
            else:
                self._hint_left_offset_median = 0.0
                self._hint_right_offset_median = 0.0
            self._hint_enough = True

    def update_control_inputs(
        self,
        manual_start: Optional[bool] = None,
        sig_recog: Optional[int] = None,
        road_blocked: Optional[bool] = None,
    ) -> None:
        """/manual_start(Bool)、/sig_recog(Int32)、/road_blocked(Bool) の最新値をホールドする。"""
        with self._ctrl_lock:
            if manual_start is not None:
                self._manual_start_mb = bool(manual_start)
            if sig_recog is not None:
                self._sig_recog_mb = int(sig_recog)
            if road_blocked is not None:
                blocked = bool(road_blocked)
                if not blocked:
                    self._road_blocked_since = None
                elif self._road_blocked_state is not True:
                    self._road_blocked_since = time.time()
                self._road_blocked_mb = blocked
                self._road_blocked_state = blocked

    def _get_control_snapshot(self) -> Tuple[Optional[bool], Optional[int], Optional[bool]]:
        with self._ctrl_lock:
            return self._manual_start_mb, self._sig_recog_mb, self._road_blocked_mb

    def _consume_control_inputs(self) -> None:
        """manual_start・sig_recog のラッチ値を消費済みとしてクリアする。"""
        with self._ctrl_lock:
            self._manual_start_mb = None
            self._sig_recog_mb = None

    def _clear_road_blocked_mailbox(self) -> None:
        """road_blocked の保持値を外部イベントなしにクリアする。"""

        with self._ctrl_lock:
            self._road_blocked_mb = None
            self._road_blocked_state = None
            self._road_blocked_since = None

    def _is_road_blocked_sustained(self) -> bool:
        """road_blocked=True が所定時間継続しているかを確認する。"""
        with self._ctrl_lock:
            active = self._road_blocked_state is True
            started = self._road_blocked_since

        if not active or started is None:
            return False
        return (time.time() - started) >= self.road_blocked_confirmation_sec

    # ========================= 周期処理（唯一の状態更新点） =========================
    def tick(self) -> FollowerOutput:
        """1周期の更新処理。
        手順:
          1) mailbox を snapshot & クリア（ごく短いロック区間）
          2) Route → Pose → Hint の順に適用
          3) 本処理（到達判定・回避・滞留など）
        """
        # --- 1) 受け渡し箱 snapshot ---
        with self._inbox_lock:
            route_msg = self._route_mailbox
            pose_msg = self._pose_mailbox
            self._route_mailbox = None
            self._pose_mailbox = None

        # --- 2-1) Route 適用（先に適用して以降の計算前提を更新） ---
        if route_msg is not None:
            self._apply_route(route_msg)

        # --- 2-2) Pose 適用（最新自己位置を更新し履歴に積む） ---
        if pose_msg is not None:
            self._apply_pose(pose_msg)

        # --- 2-3) Hint スナップショット ---
        fb_major, med_l, med_r, enough = self._get_hint_snapshot()

        # --- 3) Control スナップショット ---
        manual_start, sig_recog, road_blocked = self._get_control_snapshot()

        # --- 4) 本処理 ---
        previous_state = (self.status, self.index)
        output = self._tick_main(
            fb_major,
            med_l,
            med_r,
            enough,
            manual_start,
            sig_recog,
            road_blocked,
        )
        if self._task_a_closure:
            # 回避候補の評価時に確定した封鎖を、局所回避再試行より優先する。
            if self.status != FollowerStatus.WAITING_REROUTE:
                self.last_stagnation_reason = self._task_a_closure
                self._discard_advice()
                self._enter_waiting_reroute()
            output = FollowerOutput(None, self._make_state_dict())
        elif output.target_pose is not None and self.route and self.current_pose is not None:
            wp = self.route.waypoints[self.index]
            if (wp.task_a_edge == 'return'
                    and self.status in (FollowerStatus.RUNNING, FollowerStatus.AVOIDING)):
                condition = self._task_a_path_status((self.current_pose, output.target_pose))
                if condition != 'clear':
                    self.last_stagnation_reason = 'task_a_path_' + condition
                    output = FollowerOutput(None, self._make_state_dict())
        if (self.status, self.index) != previous_state:
            self.stagnation_hold_start = None
        if (self.advice_request_context is not None
                and (self.advice_request_context[:2] != (self.route_version, self.index)
                     or self.status not in (FollowerStatus.RUNNING,
                                            FollowerStatus.STAGNATION_DETECTED)
                         and not (self._advice_purpose != "classify"
                                  and self.status == FollowerStatus.WAITING_OBSTACLE))):
            self._discard_advice()
        return output

    # ========================= 内部適用処理 =========================
    def _apply_route(self, route: Route) -> None:
        """新ルート適用。関連状態を初期化し、滞留グレース期間を設定。"""
        if self._task_a_closure and route.version <= self.route_version:
            return
        self._task_a_closure = ''
        self._task_a_episode = None
        previous_stop = (self.get_current_waypoint()
                         if self.status in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP)
                         else None)
        self.route = route
        self.route_active = True
        self.route_version = route.version
        self._signal_queue_following = False
        self._reset_recovery()
        if route.waypoints:
            self.index = max(0, min(route.start_index, len(route.waypoints) - 1))
        else:
            self.index = 0
        if route.require_manual_start:
            self.status = FollowerStatus.IDLE
            if previous_stop is not None:
                self._route_start_requires_manual = True
            self._consume_control_inputs()
        elif previous_stop is not None:
            next_wp = route.waypoints[self.index] if route.waypoints else None
            same_stop = (
                next_wp is not None and next_wp.label == previous_stop.label
                and next_wp.line_stop == previous_stop.line_stop
                and next_wp.signal_stop == previous_stop.signal_stop
                and self._euclid_xy(next_wp.pose, previous_stop.pose) <= 1e-6)
            self.status = FollowerStatus.ALIGNING_STOP if same_stop else FollowerStatus.IDLE
            if not same_stop:
                self._route_start_requires_manual = True
            self._consume_control_inputs()
        elif self.status in (FollowerStatus.AVOIDING, FollowerStatus.STAGNATION_DETECTED,
                             FollowerStatus.WAITING_OBSTACLE, FollowerStatus.OBSERVING_SIDE):
            self.status = FollowerStatus.RUNNING
            self._consume_control_inputs()
        self._stop_alignment_target = None
        # リルート判定に使用した road_blocked のラッチ値を、新ルート適用のタイミングで破棄する。
        self._clear_road_blocked_mailbox()
        self.pose_hist.clear()
        self.stagnation_hold_start = None
        self.avoid_active = False
        self.avoid_completed = False
        self.avoid_subgoals.clear()
        self.avoid_attempt_count = 0
        self._avoid_candidate_history.clear()
        self._avoid_candidate_context = None
        self._avoid_progress_goal = None
        self.last_applied_offset_m = 0.0
        self._discard_advice()
        self._advice_stop_since = None
        self._advice_episode_done = False
        self._obstacle_observation = ('', -1.0, '')
        self._obstacle_observation_context = None
        self._advice_failure_reason = ''
        self.obstacle_wait_until = None
        self.last_stagnation_reason = ""
        self.reroute_wait_start = None
        self.reroute_wait_deadline = None
        self._reroute_stop_since = None
        self.reroute_request_context = None
        self._obstacle_retry_pending = False
        self.stagnation_grace_until = time.time() + self.stagnation_grace_sec
        if route.waypoints and self.status != FollowerStatus.ALIGNING_STOP:
            self.last_target = route.waypoints[self.index].pose
        else:
            self.last_target = None
        self.log(f"[FollowerCore] Route適用 version={route.version} waypoints={len(route.waypoints)} start_index={route.start_index}")

    def _apply_pose(self, pose: Pose) -> None:
        """最新ポーズを反映し、履歴をメンテナンス。"""
        quaternion = (pose.orientation_x, pose.orientation_y,
                      pose.orientation_z, pose.orientation_w)
        # Core の yaw-only Pose は引き続き有効。明示された quaternion は全成分を検証する。
        quaternion_invalid = any(value is not None for value in quaternion) and (
            any(value is None or not math.isfinite(value) for value in quaternion)
            or abs(sum(value * value for value in quaternion) - 1.0) > 1e-3
        )
        self._pose_invalid = (not all(math.isfinite(value) for value in (pose.x, pose.y, pose.yaw))
                              or quaternion_invalid)
        if self._pose_invalid:
            self.current_pose = None
            self.pose_hist.clear()
            return
        self.current_pose = pose
        now = time.time()
        self._pose_received_time = now
        self.pose_hist.append((now, pose))
        # 古い履歴掃除（窓の2〜3倍 or 10s の大きい方）
        limit = max(3.0 * self.window_sec, 10.0)
        while self.pose_hist and (now - self.pose_hist[0][0]) > limit:
            self.pose_hist.popleft()

    # ========================= 本処理（状態遷移・判定） =========================
    def _tick_main(
        self,
        fb_major: bool,
        med_l: float,
        med_r: float,
        enough: bool,
        manual_start: Optional[bool],
        sig_recog: Optional[int],
        road_blocked: Optional[bool],
    ) -> FollowerOutput:
        if self._pose_invalid:
            self._consume_control_inputs()
            if self.status in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP):
                self.status = FollowerStatus.ALIGNING_STOP
            return FollowerOutput(None, self._make_state_dict())
        if self._task_a_closure:
            return FollowerOutput(None, self._make_state_dict())
        # ERROR/FINISHED は状態監視のみ
        if self.status in (FollowerStatus.ERROR, FollowerStatus.FINISHED):
            return FollowerOutput(None, self._make_state_dict())

        # IDLEでルートが設定されたらRUNNINGに遷移
        if self.status == FollowerStatus.IDLE:
            if self.route_active:
                if (self.start_immediately and not self.route.require_manual_start
                        and not self._route_start_requires_manual) or bool(manual_start):
                    self._consume_control_inputs()
                    self._route_start_requires_manual = False
                    self.log(f"[FollowerCore] IDLE -> RUNNING index={self.index}")
                    self.status = FollowerStatus.RUNNING
                    if not math.isfinite(self._signal_queue_stop_ahead_distance()):
                        return FollowerOutput(self.route.waypoints[self.index].pose, self._make_state_dict())
            if self.status == FollowerStatus.IDLE:
                return FollowerOutput(None, self._make_state_dict())

        # RUNNING/AVOIDING/ALIGNING_STOP/WAITING_STOP/WAITING_REROUTE
        if self.route is None or not self.route.waypoints:
            self.status = FollowerStatus.ERROR
            return FollowerOutput(None, self._make_state_dict())

        # 現在地必須
        if self.current_pose is None:
            return FollowerOutput(self.last_target, self._make_state_dict())

        if (self.status not in (FollowerStatus.ALIGNING_STOP, FollowerStatus.WAITING_STOP)
                and (self._signal_queue_following
                     or math.isfinite(self._signal_queue_stop_ahead_distance()))):
            return self._tick_signal_queue()

        if self.status == FollowerStatus.OBSERVING_SIDE:
            yaw_error = math.remainder(self.last_target.yaw - self.current_pose.yaw, 2 * math.pi)
            if (not road_blocked and enough and self._advice_hint_fresh()
                    and time.time() < self._side_observation_deadline
                    and abs(yaw_error) > self.stop_alignment_yaw_tolerance_rad):
                return FollowerOutput(self.last_target, self._make_state_dict())
            # 新しい方位から取得した観測だけで次の進路を評価する。
            with self._hint_lock:
                self._hint_cache.clear()
                self._hint_enough = False
                self._hint_received_time = None
            self.last_target = self.route.waypoints[self.index].pose
            self.status = FollowerStatus.WAITING_OBSTACLE
            self._obstacle_retry_since = None
            self.obstacle_wait_until = None
            return FollowerOutput(self.last_target, self._make_state_dict())

        active_wp = self.route.waypoints[self.index]
        episode = self._task_a_episode
        if episode and (episode.edge != active_wp.task_a_edge
                        or (self.status == FollowerStatus.RUNNING
                            and episode.passed(self.current_pose, active_wp.pose, self.arrival_threshold))):
            self._task_a_episode = None
        recovery_output = None if active_wp.task_a_edge else self._tick_recovery(fb_major, enough)
        if recovery_output is not None:
            return recovery_output

        # 最終回復で復帰点が進んだ場合も、その点の停止条件を同周期に適用する。
        cur_wp = self.route.waypoints[self.index]
        cur_pose = self.current_pose

        retry_output = self._tick_obstacle_retry(fb_major, enough)
        if retry_output is not None:
            return retry_output

        local_goal_reached = (
            self.status == FollowerStatus.AVOIDING and self.avoid_active and self.avoid_subgoals
            and self._euclid_xy(cur_pose, self.avoid_subgoals[0][1]) < .25)
        # ヒント不足も停止確認時から不明として扱い、滞留検出や計測復旧で期限を後ろへずらさない。
        if (self.use_ai_advice
                and self.status in (FollowerStatus.RUNNING, FollowerStatus.AVOIDING,
                                    FollowerStatus.STAGNATION_DETECTED, FollowerStatus.WAITING_OBSTACLE)
                and not (self.status == FollowerStatus.RUNNING
                         and self._euclid_xy(cur_pose, cur_wp.pose) < self.arrival_threshold)
                and not local_goal_reached
                and not (enough and self._advice_hint_fresh()) and self._is_currently_stopped()):
            return self._retry_obstacle('no_hint')

        # 停止と前方遮蔽の継続を追跡する（助言の問い合わせ条件）。
        self._update_advice_trigger(fb_major, enough)

        # --- 1) 回避中の処理 ---
        if self.status == FollowerStatus.AVOIDING and self.avoid_active and self.avoid_subgoals:
            label, _ = self.avoid_subgoals[0]
            if local_goal_reached:
                self.log(f"[FollowerCore] Avoidance sub-goal reached: {label}")
                self.avoid_subgoals.popleft()
                self.stagnation_hold_start = None
                if self.avoid_subgoals:
                    next_label, next_pose = self.avoid_subgoals[0]
                    self.log(f"[FollowerCore] Proceed to next avoidance step: {next_label}")
                    self.last_target = next_pose
                    with self._wheel_motion_lock:
                        self._avoid_subgoal_motion_sequence = self._wheel_motion_sequence
                    return FollowerOutput(next_pose, self._make_state_dict())
                else:
                    # すべて消化 → 本来WPへ復帰
                    self.avoid_active = False
                    self.avoid_completed = True
                    self.status = FollowerStatus.RUNNING
                    if self.route is not None and self.route.waypoints:
                        rejoin_index = self._decide_rejoin_index_after_avoidance(
                            self.current_pose, self.route, self.index
                        )
                        self._task_a_episode = None
                        self.index = rejoin_index
                        rejoin_wp = self.route.waypoints[self.index]
                        self.last_target = rejoin_wp.pose
                        self.log(
                            "[FollowerCore] Avoidance completed. Back to main route. "
                            f"rejoin_index={self.index}"
                        )
                        return FollowerOutput(rejoin_wp.pose, self._make_state_dict())

                    self.last_target = cur_wp.pose
                    self.log("[FollowerCore] Avoidance completed. Back to main route.")
                    return FollowerOutput(cur_wp.pose, self._make_state_dict())

            # 明示された道路封鎖は、その確認時間を待って再経路へ進む。
            # 先に短い再試行へ入ると、封鎖の継続確認を迂回してしまう。
            progress_expired = self._avoidance_progress_expired(cur_pose, self.avoid_subgoals[0][1])
            if road_blocked is True:
                if self._is_currently_stopped() and self._is_road_blocked_sustained():
                    self.last_stagnation_reason = 'road_blocked'
                    self._discard_advice()
                    self._enter_waiting_reroute()
                elif progress_expired:
                    return self._retry_obstacle('avoidance_no_progress')
                return FollowerOutput(self.last_target, self._make_state_dict())

            # 現サブゴールで並進・旋回した後の再停止は、10秒の再試行へ進む。
            # 全サンプルの移動世代を使い、tick間の移動も欠測復旧と区別する。
            with self._wheel_motion_lock:
                moved = self._wheel_motion_sequence != self._avoid_subgoal_motion_sequence
            if (moved and enough and self._advice_hint_fresh() and fb_major
                    and self._is_currently_stopped()):
                return self._retry_obstacle('avoidance_failed')

            if progress_expired:
                return self._retry_obstacle('avoidance_no_progress')

            # 一度も動いていない回避は、グレース期間後に設定された滞留時間を確認する。
            if time.time() >= self.stagnation_grace_until and self._check_stagnation_tick(exclude_stop=False):
                return self._retry_obstacle("avoidance_failed")
            return FollowerOutput(self.last_target, self._make_state_dict())

        # 初回の障害物停止を分類する。回避中の到達・再停止は上で処理する。
        # 判定中と通過待ちには有効な走行目標を配信しない。
        ai_output = self._tick_obstacle_advice(cur_wp, cur_pose, fb_major, med_l, med_r, enough)
        if ai_output is not None:
            return ai_output

        # --- 2) 停止点での方位合わせと待機 ---
        if self.status == FollowerStatus.ALIGNING_STOP:
            return self._tick_stop_alignment(cur_wp, cur_pose)

        if self.status == FollowerStatus.WAITING_STOP:
            can_resume = False
            if cur_wp.signal_stop:
                can_resume = bool(manual_start) or (sig_recog == 1)
            else:
                can_resume = bool(manual_start)
            # 待機中の微小なyaw変動で旋回を繰り返さない。解除時は通常の許容角を使う。
            if (not self._is_stop_alignment_stopped()
                    or not self._stop_heading_aligned(cur_wp, cur_pose, 1.0 if can_resume else 1.5)):
                return self._begin_stop_alignment(cur_wp, cur_pose)
            if not can_resume:
                return FollowerOutput(self.last_target, self._make_state_dict())

            # 解除：次WP or FINISHED
            self._consume_control_inputs()
            self._stop_alignment_target = None
            self._signal_queue_following = False
            if self.index < len(self.route.waypoints) - 1:
                self.index += 1
                next_wp = self.route.waypoints[self.index]
                self.avoid_active = False
                self.avoid_subgoals.clear()
                self.avoid_attempt_count = 0
                self.last_applied_offset_m = 0.0
                self.last_target = next_wp.pose
                self.status = FollowerStatus.RUNNING
                self.stagnation_grace_until = time.time() + 1.0  # 短い猶予で誤検知防止
                self.log(f"[FollowerCore] STOP解除 -> RUNNING index={self.index}")
                return FollowerOutput(next_wp.pose, self._make_state_dict())
            else:
                self.status = FollowerStatus.FINISHED
                self.log("[FollowerCore] STOP解除 -> FINISHED (last waypoint)")
                return FollowerOutput(None, self._make_state_dict())

        # --- 2.5) AI無効時も、既に開始した通過待ちは期限まで維持する ---
        if self.status == FollowerStatus.WAITING_OBSTACLE:
            if enough and self._advice_hint_fresh() and not fb_major:
                # 前方が空いた。待機を終えてそのまま追従へ戻る。前車が動き出した場合も
                # ここを通り、追い越さずに追従する形になる。
                self.status = FollowerStatus.RUNNING
                self.obstacle_wait_until = None
                self.last_stagnation_reason = ""
                self.stagnation_grace_until = time.time() + self.stagnation_grace_sec
                self.log("[FollowerCore] Obstacle cleared during wait -> RUNNING")
                return FollowerOutput(self.last_target, self._make_state_dict())
            if self.obstacle_wait_until is not None and time.time() < self.obstacle_wait_until:
                return FollowerOutput(self.last_target, self._make_state_dict())
            if not self._is_currently_stopped():
                return FollowerOutput(self.last_target, self._make_state_dict())

            # 待機上限を過ぎても解消しない。従来の回避を 1 回試みる。
            self.obstacle_wait_until = None
            _, wait_med_l, wait_med_r, wait_enough = self._get_hint_snapshot()
            if not wait_enough or not self._advice_hint_fresh():
                return FollowerOutput(self.last_target, self._make_state_dict())
            if self._start_avoidance_sequence(cur_wp, cur_pose, wait_med_l, wait_med_r):
                self.status = FollowerStatus.AVOIDING
                self.last_stagnation_reason = "wait_timeout"
                self.log("[FollowerCore] Wait timeout -> start avoidance")
                return FollowerOutput(self.last_target, self._make_state_dict())
            return self._keep_waiting_without_room()

        # --- 3) WAITING_REROUTE の解除・タイムアウト管理 ---
        if self.status == FollowerStatus.WAITING_REROUTE:
            if (enough and self._advice_hint_fresh() and not fb_major
                    and not self._is_road_blocked_sustained()):
                self._retry_obstacle('front_cleared')
                self._tick_obstacle_retry(fb_major, enough)
                if ((cur_wp.line_stop or cur_wp.signal_stop)
                        and self._euclid_xy(cur_pose, cur_wp.pose) < self.arrival_threshold):
                    return self._begin_stop_alignment(cur_wp, cur_pose)
                return FollowerOutput(self.last_target, self._make_state_dict())
            # 解除判定
            if self.route_active:
                self.log(f"[FollowerCore] WAITING_REROUTE -> RUNNING index={self.index}")
                next_wp = self.route.waypoints[self.index]
                self.last_target = next_wp.pose
                self.status = FollowerStatus.RUNNING
                return FollowerOutput(next_wp.pose, self._make_state_dict())
            # タイムアウト管理
            now = time.time()
            if self.reroute_wait_deadline and now >= self.reroute_wait_deadline:
                return self._retry_obstacle("reroute_timeout")
            elif self.reroute_wait_start and (now - self.reroute_wait_start) > self.reroute_timeout_sec:
                return self._retry_obstacle("reroute_timeout")
            return FollowerOutput(self.last_target, self._make_state_dict())

        # 助言待機は次周期にも再評価する。結果・期限切れ・前方解消で通常判断へ戻る。
        waiting_for_advice = self.status == FollowerStatus.STAGNATION_DETECTED
        if waiting_for_advice:
            self.status = FollowerStatus.RUNNING
            if not self._is_currently_stopped() or not (enough and fb_major):
                self._discard_advice()
                self.stagnation_hold_start = None
                waiting_for_advice = False

        # --- 4) RUNNING の到達判定 ---
        if self.status == FollowerStatus.RUNNING:
            dist = self._euclid_xy(cur_pose, cur_wp.pose)
            if dist < self.arrival_threshold:
                return self._arrive_at_waypoint(cur_wp, cur_pose)

            # --- 未到達：滞留判定（グレース期間内はスキップ） ---
            exclude_stop = False
            if cur_wp.line_stop or cur_wp.signal_stop:
                # 停止系WPでも停止線に到達する前は滞留判定を有効にする
                exclude_stop = dist < self.arrival_threshold

            if waiting_for_advice or time.time() >= self.stagnation_grace_until:
                if waiting_for_advice or self._check_stagnation_tick(
                        exclude_stop=exclude_stop or (
                            enough and not fb_major and not self._is_road_blocked_sustained())):
                    self.status = FollowerStatus.STAGNATION_DETECTED
                    # 滞留検知をトリガとして road_blocked を最優先で確認する。
                    if self._is_road_blocked_sustained():
                        self.last_stagnation_reason = "road_blocked"
                        self._consume_control_inputs()
                        self._enter_waiting_reroute()
                        return FollowerOutput(self.last_target, self._make_state_dict())

                    # 前方閉塞時は、許容幅内に成立する回避だけを候補にする。
                    if not enough or not self._advice_hint_fresh():
                        return self._retry_obstacle("no_hint")

                    if not fb_major:
                        # 前方遮蔽が継続していないため監視継続のみ行う。
                        self.status = FollowerStatus.RUNNING
                        self.last_stagnation_reason = ""
                        self.log("[FollowerCore] Stagnation cleared by hint -> continue RUNNING")
                        return FollowerOutput(self.last_target, self._make_state_dict())

                    self.last_stagnation_reason = "front_blocked"

                    # AI 助言を使う場合、到着済みなら採用し、未着なら待機上限まで待つ。
                    advice = None
                    if self.use_ai_advice:
                        advice = self._take_advice_for_current_waypoint()
                        if advice is None and self._advice_inflight and \
                                not self._advice_wait_elapsed():
                            self.status = FollowerStatus.STAGNATION_DETECTED
                            return FollowerOutput(self.last_target, self._make_state_dict())
                        if advice is not None and advice.action == "wait":
                            return self._enter_waiting_obstacle(advice)

                    success = self._start_avoidance_sequence(
                        cur_wp, cur_pose, med_l, med_r, advice)
                    if success:
                        self.status = FollowerStatus.AVOIDING
                        return FollowerOutput(self.last_target, self._make_state_dict())

                    return self._keep_waiting_without_room()

            # 到達していないが滞留でもない → 目標の再提示（保険）
            return FollowerOutput(self.last_target, self._make_state_dict())

        # それ以外の状態はここには来ないはずだが保険
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _arrive_at_waypoint(self, cur_wp: Waypoint, cur_pose: Pose) -> FollowerOutput:
        # STOP系
        if cur_wp.line_stop or cur_wp.signal_stop:
            return self._begin_stop_alignment(cur_wp, cur_pose)
        # 次WPへ
        if self.index < len(self.route.waypoints) - 1:
            self.index += 1
            next_wp = self.route.waypoints[self.index]
            self.avoid_active = False
            self.avoid_subgoals.clear()
            self.avoid_attempt_count = 0
            self.last_applied_offset_m = 0.0
            self.last_target = next_wp.pose
            self.log(f"[FollowerCore] Proceed to next waypoint index={self.index}, pose=({next_wp.pose.x:.2f}, {next_wp.pose.y:.2f})")
            return FollowerOutput(next_wp.pose, self._make_state_dict())
        # 終端
        self.status = FollowerStatus.FINISHED
        self.log("[FollowerCore] Final waypoint reached -> FINISHED")
        return FollowerOutput(None, self._make_state_dict())

    def _tick_signal_queue(self) -> FollowerOutput:
        """接近区間では前方の開通を待ち、既存WPだけを追従する。"""
        if not self._signal_queue_following:
            self._obstacle_observation = ('', -1.0, '')
            self._obstacle_observation_context = None
        self._signal_queue_following = True
        if (self.status in (FollowerStatus.AVOIDING, FollowerStatus.WAITING_REROUTE)
                or self.avoid_active or self._recovery_active or self._recovery_required
                or self._recovery_no_space_since is not None or self._recovery_failures):
            self._reset_recovery()
        self._discard_advice()
        self._advice_stop_since = None
        self._advice_episode_done = False
        self._advice_failure_reason = ''
        self._obstacle_retry_pending = False
        self.obstacle_wait_until = None
        self.reroute_wait_start = self.reroute_wait_deadline = self._reroute_stop_since = None
        self.reroute_request_context = None
        self.avoid_active = self.avoid_completed = False
        self.avoid_subgoals.clear()
        self.route_active = True
        self.stagnation_hold_start = None
        self._consume_control_inputs()

        with self._hint_lock:
            front_clear = (
                self._hint_enough and self._hint_received_time is not None
                and 0.0 <= time.time() - self._hint_received_time <= self.advice_hint_timeout_sec
                and not self._hint_front_blocked_majority and not self._hint_front_blocked_latest)
        if not front_clear:
            self.status = FollowerStatus.WAITING_OBSTACLE
            self.last_stagnation_reason = 'signal_queue_blocked'
            self.last_target = None
            return FollowerOutput(None, self._make_state_dict())

        self.status = FollowerStatus.RUNNING
        self.last_stagnation_reason = ''
        waypoint = self.route.waypoints[self.index]
        if self._euclid_xy(self.current_pose, waypoint.pose) < self.arrival_threshold:
            return self._arrive_at_waypoint(waypoint, self.current_pose)
        self.last_target = waypoint.pose
        return FollowerOutput(self.last_target, self._make_state_dict())

    def validate_stop_alignment_parameters(self) -> float:
        """停止方位の許容角を検査する。"""
        try:
            tolerance = float(self.stop_alignment_yaw_tolerance_rad)
        except (TypeError, ValueError) as error:
            raise ValueError('stop_alignment_yaw_tolerance_rad は0より大きくpi未満の有限値が必要です') from error
        if not math.isfinite(tolerance) or not 0.0 < tolerance < math.pi:
            raise ValueError('stop_alignment_yaw_tolerance_rad は0より大きくpi未満の有限値が必要です')
        for name in ('stop_alignment_linear_speed_tolerance_mps',
                     'stop_alignment_angular_speed_tolerance_rps',
                     'stop_alignment_stop_hold_sec'):
            try:
                value = float(getattr(self, name))
            except (TypeError, ValueError) as error:
                raise ValueError(f'{name} は正の有限値が必要です') from error
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} は正の有限値が必要です')
        return tolerance

    def _stop_heading_aligned(self, wp: Waypoint, pose: Pose, multiplier: float = 1.0) -> bool:
        if not all(math.isfinite(v) for v in (wp.pose.yaw, pose.yaw)):
            return False
        tolerance = self.validate_stop_alignment_parameters()
        error = math.atan2(math.sin(wp.pose.yaw - pose.yaw),
                           math.cos(wp.pose.yaw - pose.yaw))
        return abs(error) <= tolerance * multiplier

    def _begin_stop_alignment(self, wp: Waypoint, pose: Pose) -> FollowerOutput:
        """到達時のXYを保持して、停止WPの登録方位へその場旋回する。"""
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw, wp.pose.yaw)):
            self.status = FollowerStatus.ERROR
            self.last_target = None
            self._stop_alignment_target = None
            self._consume_control_inputs()
            return FollowerOutput(None, self._make_state_dict())
        yaw = math.atan2(math.sin(wp.pose.yaw), math.cos(wp.pose.yaw))
        self._stop_alignment_target = Pose(
            pose.x, pose.y, yaw, 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
        self.last_target = self._stop_alignment_target
        self.status = FollowerStatus.ALIGNING_STOP
        self.stagnation_hold_start = None
        self._discard_advice()
        return self._tick_stop_alignment(wp, pose)

    def _tick_stop_alignment(self, wp: Waypoint, pose: Pose) -> FollowerOutput:
        # 方位完了前の入力は、待機へ入った後の解除に持ち越さない。
        self._consume_control_inputs()
        if self._stop_alignment_target is None:
            return self._begin_stop_alignment(wp, pose)
        self.last_target = self._stop_alignment_target
        if self._stop_heading_aligned(wp, pose) and self._is_stop_alignment_stopped():
            self.status = FollowerStatus.WAITING_STOP
            self.log('[FollowerCore] STOP heading aligned and wheels stopped -> WAITING_STOP')
        return FollowerOutput(self.last_target, self._make_state_dict())

    # ========================= AI 助言 =========================
    def update_layer_clearance(self, left_open_m: float, right_open_m: float,
                               observed_age: float = 0.0) -> None:
        """層スライス由来の実測空き幅を受け取る.

        Args:
            left_open_m (float): 左へ使用可能な横移動量 [m].
            right_open_m (float): 右へ使用可能な横移動量 [m].
            observed_age (float): 使用した最古の観測からの経過秒数.
        """
        with self._hint_lock:
            if not math.isfinite(observed_age) or observed_age < 0.0:
                self._layer_stamp = None
                return
            self._layer_left_open_m = self._positive_clearance(left_open_m)
            self._layer_right_open_m = self._positive_clearance(right_open_m)
            self._layer_stamp = time.time() - observed_age

    def clear_layer_clearance(self) -> None:
        """未観測の通知で層由来の追加制約を解除する。採取幅は保持する。"""
        with self._hint_lock:
            self._layer_stamp = None

    def _get_layer_clearance(self) -> Tuple[float, float, bool]:
        """実測空き幅と、その値が新しいかを返す."""
        with self._hint_lock:
            left = self._layer_left_open_m
            right = self._layer_right_open_m
            stamp = self._layer_stamp
        if stamp is None or not 0.0 <= time.time() - stamp <= self.layer_clearance_timeout_sec:
            return 0.0, 0.0, False
        return left, right, True

    def take_advice_request(self) -> Optional[AdviceRequestSpec]:
        """助言を要求すべき状態なら、要求の条件を返す（1 回だけ）.

        Node は毎周期これを呼び、戻り値がある場合に action の goal を送る。
        返した時点で問い合わせ中として扱うため、同じ要求が二重に出ることはない。
        """
        if (not self.use_ai_advice or self._advice_inflight
                or self._signal_queue_following
                or math.isfinite(self._signal_queue_stop_ahead_distance())):
            return None
        if self.route is None or not self.route.waypoints:
            return None
        if self._advice_result is not None:
            return None
        now = time.time()
        if not self._advice_budget_available(now):
            return None
        special = self._special_request()
        if special is None:
            if self._advice_episode_done or self._recovery_required:
                return None
            if self.status not in (FollowerStatus.RUNNING, FollowerStatus.STAGNATION_DETECTED):
                return None
            if self._advice_stop_since is None:
                return None
            # 通常分類は停止確認からの期限内だけ要求する。期限後の滞留や
            # 入力欠落でも、timeout=0の要求を周期ごとに再発行しない。
            if now - self._advice_stop_since >= self.advice_wait_limit_sec:
                return None
            if now-self._advice_stop_since < self.advice_trigger_hold_sec:
                return None
            if not self._advice_cooldown_elapsed(now):
                return None
        purpose, context_json = special or ('classify', '')
        self._advice_purpose = purpose
        wp = self.route.waypoints[self.index]
        _, med_l, med_r, _ = self._get_hint_snapshot()
        left_max, right_max = self._effective_side_limits(wp)
        self._advice_inflight = True
        self._advice_failure_reason = ''
        self._advice_sequence += 1
        self.advice_request_context = (self.route_version, self.index, self._advice_sequence)
        self._advice_request_time = now
        self._advice_call_times.append(now)
        self._advice_call_total += 1
        self._advice_last_call_time = now
        self._advice_last_call_pose = self.current_pose
        self.log(
            f"[FollowerCore] Request AI advice index={self.index} "
            f"left_max={left_max:.2f} right_max={right_max:.2f} "
            f"calls={self._advice_call_total}")
        return AdviceRequestSpec(
            context=self.advice_request_context,
            purpose=purpose, context_json=context_json,
            timeout_sec=(self.recovery_reply_timeout_sec if purpose == "recovery" else
                         max(0., self.advice_wait_limit_sec-(now-self._advice_stop_since))),
            waypoint_label=wp.label,
            waypoint_left_open_m=left_max,
            waypoint_right_open_m=right_max,
            front_clearance_m=self._hint_front_clearance_latest,
            hint_left_offset_m=med_l,
            hint_right_offset_m=med_r,
            min_offset_m=self.avoid_min_offset_m,
            max_offset_m=self.avoid_max_offset_m,
            signal_queue_stop_ahead_m=self._signal_queue_stop_ahead_distance(),
        )

    def submit_advice(self, decision: Optional[AdviceDecision], reason: str = "",
                      context: Optional[Tuple[int, int, int]] = None) -> bool:
        """助言の結果を受け取る。採用できない場合は decision=None を渡す."""
        if context is not None and (
                context != self.advice_request_context
                or context[:2] != (self.route_version, self.index)):
            return False
        self._advice_inflight = False
        self.advice_request_context = None
        self._advice_failure_reason = reason
        self._advice_result = decision
        self._advice_result_index = self.index if decision is not None else -1
        self._advice_result_version = self.route_version if decision is not None else -1
        self._obstacle_observation_context = (self.route_version, self.index)
        if decision is not None and math.isfinite(decision.confidence) and decision.confidence >= .5:
            self._obstacle_observation = (decision.obstacle_class or 'unknown',
                                          min(1.0, decision.confidence), decision.rationale[:500])
        else:
            self._obstacle_observation = ('unknown', -1.0, reason or 'low_confidence')
        if decision is None:
            self.log(f"[FollowerCore] AI advice unavailable: {reason}")
        else:
            self.log(
                f"[FollowerCore] AI advice received action={decision.action} "
                f"side={decision.side} offset={decision.offset_m:.2f} "
                f"wait={decision.wait_sec:.1f} class={decision.obstacle_class}")
        return True

    def _discard_advice(self) -> None:
        """状況が変わった要求・結果を失効させ、遅延応答の再利用を防ぐ。"""
        self._advice_inflight = False
        self.advice_request_context = None
        self._advice_request_time = None
        self._advice_result = None
        self._advice_result_index = self._advice_result_version = -1

    def _advice_budget_available(self, now: float) -> bool:
        """呼び出し予算が残っているか."""
        while self._advice_call_times and (now - self._advice_call_times[0]) > 60.0:
            self._advice_call_times.popleft()
        if self.advice_budget_per_min > 0 and \
                len(self._advice_call_times) >= self.advice_budget_per_min:
            return False
        if self.advice_budget_total > 0 and \
                self._advice_call_total >= self.advice_budget_total:
            return False
        return True

    def _advice_cooldown_elapsed(self, now: float) -> bool:
        """前回の問い合わせから、時間または移動距離の条件を満たしたか.

        低速の先行車へ追い付いて止まる動作を繰り返す場合に、同じ相手へ繰り返し
        問い合わせることを防ぐ。どちらか一方を満たせば再問い合わせを許す。
        """
        if self._advice_last_call_time is None:
            return True
        if (now - self._advice_last_call_time) >= self.advice_cooldown_sec:
            return True
        if self._advice_last_call_pose is not None and self.current_pose is not None:
            moved = self._euclid_xy(self.current_pose, self._advice_last_call_pose)
            if moved >= self.advice_cooldown_m:
                return True
        return False

    def _advice_wait_elapsed(self) -> bool:
        """滞留検知後、助言の到着を待つ上限を過ぎたか."""
        if self._advice_request_time is None:
            return True
        if self._advice_purpose != "classify":
            limit = self.recovery_reply_timeout_sec if self._advice_purpose == "recovery" else self.advice_wait_limit_sec
            return time.time()-self._advice_request_time >= limit
        started = (self._advice_stop_since if self._advice_stop_since is not None
                   else self._advice_request_time)
        return (time.time() - min(started, self._advice_request_time)) >= self.advice_wait_limit_sec

    def _advice_hint_fresh(self) -> bool:
        with self._hint_lock:
            stamp = self._hint_received_time
        return stamp is not None and 0.0 <= time.time() - stamp <= self.advice_hint_timeout_sec

    def _update_advice_trigger(self, fb_major: bool, enough: bool = True) -> None:
        """障害物による停止確認時に、一連の問い合わせと通過待ちを開始する。"""
        eligible = self.status in (FollowerStatus.RUNNING, FollowerStatus.AVOIDING,
                                   FollowerStatus.STAGNATION_DETECTED,
                                   FollowerStatus.WAITING_OBSTACLE)
        if (eligible and self.status == FollowerStatus.RUNNING and self.route is not None
                and self.current_pose is not None and not self.avoid_active):
            eligible = self._euclid_xy(
                self.current_pose, self.route.waypoints[self.index].pose) >= self.arrival_threshold
        fresh = enough and self._advice_hint_fresh()
        if not eligible or (fresh and not fb_major):
            self._advice_stop_since = None
            self._advice_episode_done = False
            self._advice_failure_reason = ''
            self._discard_advice()
            return
        if (not fresh or fb_major) and self._is_currently_stopped():
            if self._advice_stop_since is None:
                self._advice_stop_since = time.time()
                self._obstacle_observation = ('', -1.0, '')
                self._obstacle_observation_context = (self.route_version, self.index)
            return
        # 判定待ち中のオドメトリ途絶で期限を延長しない。通常走行で動き出したら
        # 次の停止は別の場面とし、過去の応答を取り消す。
        if self.status in (FollowerStatus.RUNNING, FollowerStatus.AVOIDING):
            self._advice_stop_since = None
            self._advice_episode_done = False
            self._advice_failure_reason = ''
            self._discard_advice()

    def _tick_obstacle_advice(self, wp: Waypoint, pose: Pose, blocked: bool,
                              left: float, right: float, enough: bool) -> Optional[FollowerOutput]:
        """通常区間の初回待機を扱う。信号待機列は専用の追従処理を優先する。"""
        if not self.use_ai_advice:
            return self._tick_obstacle_wait_without_ai(wp, pose, blocked, left, right, enough)
        waiting = self.status in (FollowerStatus.STAGNATION_DETECTED,
                                   FollowerStatus.WAITING_OBSTACLE)
        fresh = enough and self._advice_hint_fresh()
        if waiting and fresh and not blocked:
            self.status = (FollowerStatus.AVOIDING if self.avoid_active and self.avoid_subgoals
                           else FollowerStatus.RUNNING)
            self.obstacle_wait_until = None
            self.last_stagnation_reason = ''
            return FollowerOutput(self.last_target, self._make_state_dict())
        if self._advice_stop_since is None or self._advice_episode_done:
            return FollowerOutput(self.last_target, self._make_state_dict()) if waiting else None
        if self._is_road_blocked_sustained():
            self.last_stagnation_reason = 'road_blocked'
            self._discard_advice()
            self._enter_waiting_reroute()
            return FollowerOutput(self.last_target, self._make_state_dict())
        if not fresh or not self._is_currently_stopped():
            self.status = FollowerStatus.STAGNATION_DETECTED
            return FollowerOutput(self.last_target, self._make_state_dict())

        now = time.time()
        deadline = (self.obstacle_wait_until if self.obstacle_wait_until is not None
                    else self._advice_stop_since + self.max_obstacle_wait_sec)
        decision = self._take_advice_for_current_waypoint()
        fixed = (decision is not None and decision.action == 'avoid' and decision.confidence >= 0.5
                 and now - self._advice_stop_since < self.advice_wait_limit_sec
                 and decision.obstacle_class in ('cone', 'pole', 'grass', 'fixed'))
        if fixed or now >= deadline:
            self._advice_episode_done = True
            self._discard_advice()
            self.obstacle_wait_until = None
            if self._start_avoidance_sequence(wp, pose, left, right, decision if fixed else None):
                self.status = FollowerStatus.AVOIDING
                self.last_stagnation_reason = 'fixed_obstacle' if fixed else 'wait_timeout'
                return FollowerOutput(self.last_target, self._make_state_dict())
            self.avoid_active = False
            self.avoid_subgoals.clear()
            self.last_target = wp.pose
            return self._keep_waiting_without_room()
        if self.status == FollowerStatus.WAITING_OBSTACLE:
            return FollowerOutput(self.last_target, self._make_state_dict())
        unavailable = (bool(self._advice_failure_reason)
                       or not self._advice_budget_available(now)
                       or (not self._advice_inflight and not self._advice_cooldown_elapsed(now)))
        expired = self._advice_inflight and self._advice_wait_elapsed()
        if decision is not None or unavailable or expired:
            if expired:
                self._obstacle_observation = ('unknown', -1.0, 'timeout')
                self._obstacle_observation_context = (self.route_version, self.index)
            self._discard_advice()
            return self._enter_waiting_obstacle(decision or AdviceDecision(obstacle_class='unknown'))
        self.status = FollowerStatus.STAGNATION_DETECTED
        self.last_stagnation_reason = 'classifying_obstacle'
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _tick_obstacle_wait_without_ai(self, wp: Waypoint, pose: Pose, blocked: bool,
                                       left: float, right: float, enough: bool) -> Optional[FollowerOutput]:
        """通常区間の初回は停止確認から20秒待ち、最新のLiDARで回避を判断する。"""
        if self._advice_stop_since is None or self._advice_episode_done:
            return None
        if self._is_road_blocked_sustained():
            self.last_stagnation_reason = 'road_blocked'
            self._enter_waiting_reroute()
            return FollowerOutput(self.last_target, self._make_state_dict())
        self.status = FollowerStatus.WAITING_OBSTACLE
        self.obstacle_wait_until = self._advice_stop_since + self.max_obstacle_wait_sec
        fresh = enough and self._advice_hint_fresh()
        self.last_stagnation_reason = 'waiting_obstacle' if fresh else 'no_hint'
        if (not fresh or not self._is_currently_stopped()
                or time.time() < self.obstacle_wait_until):
            return FollowerOutput(self.last_target, self._make_state_dict())
        if not blocked:
            self.status = FollowerStatus.RUNNING
            self.obstacle_wait_until = None
            self.last_stagnation_reason = ''
            return FollowerOutput(self.last_target, self._make_state_dict())
        self._advice_episode_done = True
        self.obstacle_wait_until = None
        if self._start_avoidance_sequence(wp, pose, left, right):
            self.status = FollowerStatus.AVOIDING
            self.last_stagnation_reason = 'wait_timeout'
            return FollowerOutput(self.last_target, self._make_state_dict())
        return self._keep_waiting_without_room()

    def _is_currently_stopped(self) -> bool:
        """新鮮な車輪オドメトリの低速状態が観測窓全体に続いているかを判定する。"""
        now = time.time()
        with self._wheel_motion_lock:
            latest = self._wheel_last_received
            since = self._wheel_stopped_since
        return (latest is not None and since is not None
                and 0 <= now - latest <= self.wheel_odom_timeout_sec
                and now - since >= self.window_sec)

    def _is_stop_alignment_stopped(self) -> bool:
        """停止方位合わせ用の並進・旋回低速状態が、新鮮な車輪計測で続いたか判定する。"""
        now = time.time()
        with self._wheel_motion_lock:
            latest = self._wheel_last_received
            since = self._stop_alignment_stopped_since
        return (latest is not None and since is not None
                and 0 <= now - latest <= self.wheel_odom_timeout_sec
                and now - since >= self.stop_alignment_stop_hold_sec)

    def _take_advice_for_current_waypoint(self) -> Optional[AdviceDecision]:
        """現在の waypoint 向けに受領済みの助言を 1 回だけ取り出す."""
        if (self._advice_result is None or self._advice_result_index != self.index
                or self._advice_result_version != self.route_version):
            return None
        decision = self._advice_result
        self._advice_result = None
        self._advice_result_index = self._advice_result_version = -1
        return decision

    def _effective_side_limits(self, wp: Waypoint) -> Tuple[float, float]:
        """左右それぞれの採用可能な最大オフセットを求める.

        採取幅（waypoint）、実測空き幅（層スライス）、大域上限の最小値とする。
        実測空き幅が新しくない場合は採取幅と大域上限だけで決める。観測が無いことを
        「空いている」とも「塞がっている」とも扱わない。
        """
        left_limit = self._positive_clearance(wp.left_open)
        right_limit = self._positive_clearance(wp.right_open)
        left_max = min(left_limit, self.avoid_max_offset_m)
        right_max = min(right_limit, self.avoid_max_offset_m)
        layer_left, layer_right, fresh = self._get_layer_clearance()
        if fresh:
            left_max = min(left_max, layer_left)
            right_max = min(right_max, layer_right)
        return left_max, right_max

    @staticmethod
    def _positive_clearance(value: float) -> float:
        """観測済みの不正幅は、その側を利用不可として扱う。"""
        value = float(value)
        return value if math.isfinite(value) and value > 0.0 else 0.0

    def _enter_waiting_obstacle(self, advice: AdviceDecision) -> FollowerOutput:
        """移動障害の通過待ちへ入る.

        待機中は目標を変えず、前方遮蔽が解消した時点で追従へ戻る。
        待機期限は停止確認からの合計時間とし、GPTの待機時間提案で短縮しない。
        """
        if self._advice_stop_since is None:
            self._advice_stop_since = time.time()
        self.obstacle_wait_until = self._advice_stop_since + self.max_obstacle_wait_sec
        wait_sec = max(0.0, self.obstacle_wait_until - time.time())
        self.status = FollowerStatus.WAITING_OBSTACLE
        self.last_stagnation_reason = "waiting_obstacle"
        self.log(f"[FollowerCore] Wait for moving obstacle {wait_sec:.1f}s "
                 f"class={advice.obstacle_class} id={advice.request_id}")
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _signal_queue_stop_ahead_distance(self, extra_approach_m: float = 0.0) -> float:
        """待機列の接近区間に入っていれば、先頭停止線までの経路距離を返す。

        回避候補の検査では、候補の移動距離まで接近区間を広げて調べる。
        """
        if self.route is None or self.current_pose is None:
            return math.inf
        distance, previous = 0.0, self.current_pose
        for index, waypoint in enumerate(self.route.waypoints[self.index:], self.index):
            distance += self._euclid_xy(previous, waypoint.pose)
            if (not math.isfinite(distance)
                    or (self.signal_queue_approach_distance_m > 0.
                        and distance > self.signal_queue_approach_distance_m + extra_approach_m)):
                break
            if waypoint.signal_stop:
                break
            if waypoint.line_stop:
                next_stop = next((wp for wp in self.route.waypoints[index+1:]
                                  if wp.line_stop or wp.signal_stop), None)
                if next_stop is not None and next_stop.signal_stop:
                    return distance
                break
            previous = waypoint.pose
        return math.inf

    # ========================= 補助：滞留・回避・状態遷移 =========================
    def _retry_obstacle(self, reason: str) -> FollowerOutput:
        """回避動作の失敗後は停止確認から10秒で、再分類せず最新計測で再試行する。"""
        episode = self._task_a_episode
        if self.avoid_active and episode and reason in ('avoidance_failed', 'avoidance_no_progress'):
            episode.failures += 1
            if episode.failures == 3:
                self.avoid_active = False
                self.avoid_subgoals.clear()
                self.last_stagnation_reason = 'road_blocked_task_a_three_failures'
                self._discard_advice()
                self._enter_waiting_reroute()
                return FollowerOutput(None, self._make_state_dict())
        if self.avoid_active:
            self._obstacle_retry_after_avoidance = True
            self._obstacle_retry_since = time.time() if self._is_currently_stopped() else None
        elif not self._obstacle_retry_pending:
            self._obstacle_retry_after_avoidance = False
            self._obstacle_retry_since = None
        self._remember_failed_maneuver(reason)
        confirmed = (self._reroute_stop_since if self.status == FollowerStatus.WAITING_REROUTE
                     else self._advice_stop_since)
        self.status = FollowerStatus.WAITING_OBSTACLE
        self.route_active = True
        self.avoid_active = False
        self.avoid_completed = False
        self.avoid_subgoals.clear()
        self.last_target = self.route.waypoints[self.index].pose
        self.reroute_wait_start = self.reroute_wait_deadline = None
        self._reroute_stop_since = None
        self.reroute_request_context = None
        self._discard_advice()
        self._advice_stop_since = (confirmed if confirmed is not None else
                                   time.time() if self._is_currently_stopped() else None)
        self._advice_episode_done = True
        self._advice_failure_reason = ''
        self._obstacle_observation = ('unknown', -1.0, reason)
        self._obstacle_observation_context = (self.route_version, self.index)
        self.obstacle_wait_until = None
        self.stagnation_hold_start = None
        self._obstacle_retry_pending = True
        self.last_stagnation_reason = reason
        self.log(f"[FollowerCore] {reason} -> stop and reassess")
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _tick_obstacle_retry(self, blocked: bool, enough: bool) -> Optional[FollowerOutput]:
        """再確認の成功には依存せず期限を数え、最新計測が復旧したら回避を試す。"""
        if not self._obstacle_retry_pending:
            return None
        waypoint = self.route.waypoints[self.index]
        if self._euclid_xy(self.current_pose, waypoint.pose) < self.arrival_threshold:
            self._obstacle_retry_pending = False
            self.status = FollowerStatus.RUNNING
            return None
        fresh = enough and self._advice_hint_fresh()
        if fresh and not blocked:
            self._obstacle_retry_pending = False
            self.status = FollowerStatus.RUNNING
            self.last_stagnation_reason = ''
            return None
        stopped = self._is_currently_stopped()
        if self._advice_stop_since is None and stopped:
            self._advice_stop_since = time.time()
        if self._advice_stop_since is not None:
            if self._obstacle_retry_after_avoidance:
                if self._obstacle_retry_since is None and stopped:
                    self._obstacle_retry_since = time.time()
                started = self._obstacle_retry_since
                wait = self.avoidance_retry_wait_sec
            else:
                started = self._advice_stop_since
                wait = self.max_obstacle_wait_sec
            if started is None:
                return FollowerOutput(self.last_target, self._make_state_dict())
            deadline = started + wait
            # 同じ停止中に区間が補正されても待機期限を短くしない。
            self.obstacle_wait_until = max(self.obstacle_wait_until or deadline, deadline)
        if (not fresh or not stopped or self.obstacle_wait_until is None
                or time.time() < self.obstacle_wait_until):
            return FollowerOutput(self.last_target, self._make_state_dict())
        _, left, right, _ = self._get_hint_snapshot()
        if self._start_avoidance_sequence(waypoint, self.current_pose, left, right):
            self._obstacle_retry_pending = False
            self.obstacle_wait_until = None
            self.status = FollowerStatus.AVOIDING
            self.last_stagnation_reason = 'retry_unknown'
        else:
            self._note_no_space()
            self.last_stagnation_reason = 'no_space'
            self._obstacle_retry_after_avoidance = True
            self._obstacle_retry_since = time.time()
            self.obstacle_wait_until = self._obstacle_retry_since + self.avoidance_retry_wait_sec
            self._observe_open_side(waypoint)
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _observe_open_side(self, wp):
        if (not self.avoid_attempt_count
                or not self._is_currently_stopped() or not self._advice_hint_fresh()
                or self._signal_queue_following or math.isfinite(self._signal_queue_stop_ahead_distance())
                or not all(math.isfinite(v) and v >= 0 for v in (wp.left_open, wp.right_open))):
            return
        pose = self.current_pose
        angle = math.pi / 4 if wp.left_open > wp.right_open else -math.pi / 4
        self.last_target = Pose(pose.x, pose.y, math.remainder(pose.yaw + angle, 2 * math.pi))
        self.status = FollowerStatus.OBSERVING_SIDE
        self._side_observation_deadline = time.time() + self.avoidance_progress_timeout_sec

    def _keep_waiting_without_room(self) -> FollowerOutput:
        """候補不足も再試行として数え、経路を保持して10秒後に再評価する。"""
        self.status = FollowerStatus.WAITING_OBSTACLE
        self._advice_episode_done = True
        self._obstacle_retry_pending = True
        self._obstacle_retry_after_avoidance = True
        self._obstacle_retry_since = time.time() if self._is_currently_stopped() else None
        self.obstacle_wait_until = (self._obstacle_retry_since + self.avoidance_retry_wait_sec
                                    if self._obstacle_retry_since is not None else None)
        self.stagnation_hold_start = None
        self.last_stagnation_reason = 'no_space'
        self._note_no_space()
        self._observe_open_side(self.route.waypoints[self.index])
        return FollowerOutput(self.last_target, self._make_state_dict())

    def _enter_waiting_reroute(self) -> None:
        """WAITING_REROUTE へ遷移し待機窓をセット（Node側で /report_stuck を呼ぶ想定）"""
        now = time.time()
        wp = self.get_current_waypoint()
        if wp and wp.task_a_edge:
            self.avoid_attempt_count = self.current_avoidance_attempts()
            self._task_a_closure = self.last_stagnation_reason
        self._reroute_stop_since = self._advice_stop_since
        if self._reroute_stop_since is None and self._is_currently_stopped():
            self._reroute_stop_since = now
        self.status = FollowerStatus.WAITING_REROUTE
        self._obstacle_retry_pending = False
        self.route_active = False
        self.reroute_wait_start = now
        self.reroute_wait_deadline = now + self.reroute_timeout_sec
        if self._reroute_stop_since is not None:
            self.reroute_wait_deadline = min(
                self.reroute_wait_deadline, self._reroute_stop_since + self.max_obstacle_wait_sec)
        self._reroute_sequence += 1
        self.reroute_request_context = (self.route_version, self.index, self._reroute_sequence)

    def notify_reroute_failed(self, note: str = "") -> None:
        """/report_stuck が失敗した際にノード層から呼び出す。"""
        if self.status == FollowerStatus.WAITING_REROUTE:
            if self._task_a_closure:
                self.last_stagnation_reason = 'task_a_reroute_failed: ' + note
                return
            self._retry_obstacle(note or 'reroute_failed')

    def _check_stagnation_tick(self, exclude_stop: bool) -> bool:
        """車輪の低速・停止が所定時間続いたときに滞留とする。"""
        if exclude_stop or not self._is_currently_stopped():
            self.stagnation_hold_start = None
            return False
        now = time.time()
        if self.stagnation_hold_start is None:
            self.stagnation_hold_start = now
        elif now - self.stagnation_hold_start >= self.stagnation_duration_sec:
            self.stagnation_hold_start = None
            self.log('[FollowerCore] Stagnation detected by wheel odometry')
            return True
        return False

    def validate_avoidance_parameters(self) -> Tuple[float, float, float, float]:
        """回避の幾何設定を検査する。幅0は無効側として扱えるが、非有限値は許可しない。"""
        names = ('avoid_min_offset_m', 'avoid_max_offset_m',
                 'avoid_forward_clearance_m', 'avoid_back_offset_m')
        try:
            minimum, maximum, forward, back = (float(getattr(self, name)) for name in names)
        except (TypeError, ValueError) as error:
            raise ValueError('回避パラメータは有限の数値で指定してください') from error
        for name, value in zip(names, (minimum, maximum, forward, back)):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f'{name} は0以上の有限値が必要です')
        if minimum > maximum:
            raise ValueError('avoid_min_offset_m はavoid_max_offset_m以下である必要があります')
        if forward == 0.0:
            raise ValueError('avoid_forward_clearance_m は正の有限値が必要です')
        try:
            timeout = float(self.avoidance_progress_timeout_sec)
        except (TypeError, ValueError) as error:
            raise ValueError('avoidance_progress_timeout_sec は正の有限値が必要です') from error
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError('avoidance_progress_timeout_sec は正の有限値が必要です')
        return minimum, maximum, forward, back

    def _avoidance_progress_expired(self, pose: Pose, target: Pose) -> bool:
        """新鮮な自己位置で目標までの距離の改善を確認する。旋回だけでは延長しない。"""
        now = time.time()
        if self._pose_received_time is None or not 0.0 <= now - self._pose_received_time <= 1.0:
            return False
        goal = (target.x, target.y)
        distance = self._euclid_xy(pose, target)
        if self._avoid_progress_goal != goal:
            self._avoid_progress_goal = goal
            self._avoid_progress_best_distance = distance
            self._avoid_progress_since = now
        elif distance <= self._avoid_progress_best_distance - .15:
            self._avoid_progress_best_distance = distance
            self._avoid_progress_since = now
        return now - self._avoid_progress_since >= self.avoidance_progress_timeout_sec

    def _task_a_path_status(self, poses):
        grid = self._fresh_ground()
        if grid is not self._task_a_grid_source:
            # 入力は既に車体半径で縮小済み。車両離隔の0.5mを追加する。
            self._task_a_grid = grid.inflated(0.5) if grid is not None else None
            self._task_a_grid_source = grid
        return path_status(poses, self._fresh_recovery_scan(),
                           self.recovery_robot_radius_m + 0.5, self._task_a_grid)

    def _start_avoidance_sequence(self, wp: Waypoint, cur_pose: Pose,
                                  med_l: float, med_r: float,
                                  advice: Optional[AdviceDecision] = None, *,
                                  record_replaced_failure: bool = True) -> bool:
        """必要な横移動量が許容幅に収まる側を優先してL字回避を作る。

        Hint は障害物を車幅帯の外へ出すのに必要な横移動量である。実行する横移動量は
        必要量と最小オフセットの大きい方とし、WP幅・実測空き幅・大域上限の最小値に
        収まる側を優先する。各側の必要量・上限との中間・上限を調べ、必要量が上限を
        超える側も上限までの候補として調べる。同じWPでは直近の選択回数が少ない候補を
        優先し、現在の許容幅内で継続して回避を試みる。
        """
        if self._signal_queue_following or math.isfinite(self._signal_queue_stop_ahead_distance()):
            self.log('[FollowerCore] Signal queue approach: keep lane and wait for front clearance')
            return False
        try:
            minimum, maximum, forward_clearance, back_offset = self.validate_avoidance_parameters()
        except ValueError as error:
            self.log(f'[FollowerCore] Invalid avoidance settings: {error}')
            return False
        if not all(math.isfinite(value) for value in (cur_pose.x, cur_pose.y, cur_pose.yaw)):
            return False

        left_max, right_max = self._effective_side_limits(wp)

        def side_range(need: float, side_limit: float) -> Optional[Tuple[float, float]]:
            """実行できる横移動量の範囲 (下限, 上限) を返す。成立しない側は None."""
            if not all(math.isfinite(value) and value > 0.0 for value in (need, side_limit)):
                return None
            lower = max(need, minimum)
            upper = min(side_limit, maximum)
            return (lower, upper) if lower <= upper else None

        episode = self._task_a_episode
        if wp.task_a_edge == 'return':
            return False
        range_L = side_range(med_l, left_max)
        range_R = side_range(med_r, right_max)

        options: List[Tuple[str, float]] = []
        for side, interval in (("L", range_L), ("R", range_R)):
            if interval is not None:
                lower, upper = interval
                options.extend((side, value) for value in (lower, (lower + upper) / 2., upper))

        # 初回は必要量の小さい候補を優先する。切詰め候補は不足量順に並べる。
        options.sort(key=lambda x: (x[1], 0 if x[0] == "L" else 1))
        truncated = []
        for side, need, limit, interval in (("L", med_l, left_max, range_L),
                                             ("R", med_r, right_max, range_R)):
            upper = min(limit, maximum)
            if (interval is None and math.isfinite(need) and need > 0.
                    and math.isfinite(upper) and minimum <= upper and upper > 0.):
                truncated.append((need - upper, side, upper))
        fallback_options = [(side, offset) for _, side, offset in sorted(truncated)]
        options.extend(fallback_options)
        side_offset = self._offset_from_advice(advice, range_L, range_R)
        if side_offset is not None:
            options = [side_offset] + [option for option in options if option != side_offset]

        context = (self.route_version, self.index)
        if self._avoid_candidate_context != context:
            self._avoid_candidate_history.clear()
            self._avoid_candidate_context = context
        # 幅の小さな計測変動で同じ候補が未試行扱いにならないよう25cm単位で識別する。
        def candidate_key(option):
            return option[0], int(math.floor(option[1] / .25 + .5))
        unique = {}
        for option in options:
            unique.setdefault(candidate_key(option), option)
        options = sorted(unique.values(),
                         key=lambda option: self._avoid_candidate_history.count(candidate_key(option)))

        chosen = None
        for side, offset in options:
            p1, p2 = self._avoidance_subgoal_poses(
                cur_pose, side, offset, forward_clearance, back_offset)
            if not all(math.isfinite(value) for pose in (p1, p2)
                       for value in (pose.x, pose.y, pose.yaw)):
                continue
            clipped = self._fit_avoidance_before_pending_stop(wp, cur_pose, (p1, p2))
            if clipped is None:
                self.log('[FollowerCore] No avoidance segment before the unreleased STOP waypoint')
                continue
            p1, p2 = clipped
            if self._avoidance_crosses_pending_stop(wp, cur_pose, (p1, p2)):
                self.log('[FollowerCore] Reject avoidance crossing an unreleased STOP waypoint')
                continue
            chosen = (side, offset, p1, p2)
            break
        if chosen is None:
            return False
        side, offset, p1, p2 = chosen
        if (side, offset) == side_offset:
            self.log(f"[FollowerCore] Use AI advice for avoidance: side={side} "
                     f"offset={offset:.2f}m id={advice.request_id}")
        elif (side, offset) in fallback_options:
            self.log(f"[FollowerCore] Required shift exceeds side limit; "
                     f"try truncated avoidance side={side} offset={offset:.2f}m")

        # 登録して開始
        if record_replaced_failure:
            self._remember_failed_maneuver("local_plan_replaced")
        self._recovery_no_space_since = None
        self.avoid_subgoals.clear()
        self.avoid_subgoals.append((f"avoid_shift_{side}", p1))
        self.avoid_subgoals.append((f"avoid_forward_{side}", p2))
        self.avoid_active = True
        self._avoid_candidate_history.append(candidate_key((side, offset)))
        self._avoid_progress_goal = None
        if wp.task_a_edge:
            if episode is None or episode.edge != wp.task_a_edge:
                previous = self.route.waypoints[max(0, self.index-1)].pose
                angle = self._yaw_between(previous.x, previous.y, wp.pose.x, wp.pose.y)
                distance = self._hint_front_clearance_latest
                if not math.isfinite(distance):
                    distance = forward_clearance
                episode = AvoidanceEpisode(wp.task_a_edge, (cur_pose.x, cur_pose.y),
                                           (math.cos(angle), math.sin(angle)),
                                           distance + self.recovery_robot_radius_m)
                self._task_a_episode = episode
            episode.attempts += 1
            self.log(f'[Task A] {episode.edge}: 局所回避 {episode.attempts}回目')
        self.avoid_plan_sequence += 1
        self.avoid_selected_side = 'left' if side == 'L' else 'right'
        self.avoid_selected_offset_m = offset
        self.avoid_plan_version = self.route_version
        self.avoid_plan_index = self.index
        self.avoid_completed = False
        self.avoid_attempt_count += 1
        with self._wheel_motion_lock:
            self._avoid_subgoal_motion_sequence = self._wheel_motion_sequence
        self.last_applied_offset_m = -offset if side == "L" else offset
        self.last_target = p1
        self.log(f"[FollowerCore] Start avoidance: side={side} offset={offset:.2f}m")
        return True

    def _avoidance_subgoal_poses(self, pose: Pose, side: str, offset: float,
                                 forward_clearance: float, back_offset: float) -> Tuple[Pose, Pose]:
        yaw = pose.yaw
        pivot_x = pose.x - math.cos(yaw) * back_offset
        pivot_y = pose.y - math.sin(yaw) * back_offset
        lateral = offset if side == 'L' else -offset
        p1_x = pivot_x - math.sin(yaw) * lateral
        p1_y = pivot_y + math.cos(yaw) * lateral
        p1 = Pose(p1_x, p1_y, self._yaw_between(pivot_x, pivot_y, p1_x, p1_y))
        forward = back_offset + forward_clearance
        p2 = Pose(p1.x + math.cos(yaw) * forward,
                  p1.y + math.sin(yaw) * forward, yaw)
        return p1, p2

    def _avoidance_crosses_pending_stop(self, wp: Waypoint, origin: Pose,
                                       subgoals: Tuple[Pose, Pose]) -> bool:
        """待機列区間に届く回避と、近傍の未解除停止点を越える回避を拒否する。

        境界の向きは経路の進入区間を使う。停止時の注視方位とは区別する。
        対象は候補の総移動距離で届く近傍に限り、遠方の折り返しの平面は使わない。
        """
        points = (origin,) + subgoals
        reach = sum(self._euclid_xy(a, b) for a, b in zip(points, points[1:]))
        if math.isfinite(self._signal_queue_stop_ahead_distance(extra_approach_m=reach)):
            return True
        try:
            boundary = self._pending_stop_boundary(wp, origin, reach)
        except ValueError:
            return True
        if boundary is None:
            return False
        stop, nx, ny = boundary
        return any((point.x - stop.x) * nx + (point.y - stop.y) * ny > 1e-9
                   for point in points)

    def _fit_avoidance_before_pending_stop(self, wp: Waypoint, origin: Pose,
                                           subgoals: Tuple[Pose, Pose]) -> Optional[Tuple[Pose, Pose]]:
        """前進区間の終点を停止境界の10cm手前へ縮め、横移動点の越境は許さない。"""
        p1, p2 = subgoals
        reach = self._euclid_xy(origin, p1) + self._euclid_xy(p1, p2)
        try:
            boundary = self._pending_stop_boundary(wp, origin, reach)
        except ValueError:
            return None
        if boundary is None:
            return subgoals
        stop, nx, ny = boundary
        def signed(point: Pose) -> float:
            return (point.x - stop.x) * nx + (point.y - stop.y) * ny
        limit = -0.10
        if signed(origin) > 1e-9 or signed(p1) > limit + 1e-9:
            return None
        if signed(p2) <= limit:
            return subgoals
        along = signed(p2) - signed(p1)
        if along <= 1e-9:
            return None
        ratio = (limit - signed(p1)) / along
        endpoint = Pose(p1.x + ratio * (p2.x - p1.x),
                        p1.y + ratio * (p2.y - p1.y), p2.yaw)
        # 前進点が横移動点の到達半径内に重なる候補は実行しない。
        if self._euclid_xy(p1, endpoint) <= 0.25:
            return None
        self.log('[FollowerCore] Shorten avoidance forward goal to 0.10m before STOP boundary')
        return p1, endpoint

    def _pending_stop_boundary(self, wp: Waypoint, origin: Pose,
                               reach: float) -> Optional[Tuple[Pose, float, float]]:
        """近傍の最初の停止点と進入方向を返す。不正な経路幾何は使わない。"""
        route = self.route.waypoints if self.route else [wp]
        start_index = self.index if self.route else 0
        stop_index = next((i for i in range(start_index, len(route))
                           if route[i].line_stop or route[i].signal_stop), None)
        if stop_index is None:
            return None
        stop = route[stop_index].pose
        if not all(math.isfinite(v) for v in (stop.x, stop.y, stop.yaw)):
            raise ValueError('Invalid STOP pose')
        if self._euclid_xy(origin, stop) > reach + self.arrival_threshold:
            return None
        incoming = None
        for previous in reversed(route[:stop_index]):
            dx, dy = stop.x - previous.pose.x, stop.y - previous.pose.y
            length = math.hypot(dx, dy)
            if not math.isfinite(length):
                raise ValueError('Invalid STOP incoming segment')
            if length > 1e-6:
                incoming = (dx / length, dy / length)
                break
        if incoming is None:
            incoming = (math.cos(stop.yaw), math.sin(stop.yaw))
        nx, ny = incoming
        return stop, nx, ny

    def _offset_from_advice(self, advice: Optional[AdviceDecision],
                            range_left: Optional[Tuple[float, float]],
                            range_right: Optional[Tuple[float, float]]
                            ) -> Optional[Tuple[str, float]]:
        """助言された方向とオフセットを、その側で実行できる範囲へ収める.

        範囲の下限は障害物を避けるのに必要な横移動量、上限は実効上限である。
        回避が成立しない側の助言は採用しない。助言側でもクランプしているが、
        実測空き幅と必要量は Core 側にしかないため、ここでも必ず検査する。

        Returns:
            Optional[Tuple[str, float]]: 採用する (方向, オフセット[m]). 採用しない場合 None.
        """
        if advice is None or advice.action != "avoid" or advice.side not in ("L", "R"):
            return None
        side_range = range_left if advice.side == "L" else range_right
        if side_range is None:
            self.log(f"[FollowerCore] AI advice side={advice.side} has no room -> fallback")
            return None
        offset = abs(float(advice.offset_m))
        if not math.isfinite(offset):
            return None
        lower, upper = side_range
        return advice.side, min(max(offset, lower), upper)

    # ========================= 汎用ヘルパ =========================
    def _euclid_xy(self, a: Pose, b: Pose) -> float:
        return math.hypot(float(a.x) - float(b.x), float(a.y) - float(b.y))

    def _yaw_between(self, x0: float, y0: float, x1: float, y1: float) -> float:
        return math.atan2(y1 - y0, x1 - x0)

    def _make_state_dict(self) -> dict:
        """/follower_state 相当の簡易状態（Node側でROS msgへ変換）。"""
        cur_label = ""
        segment_length = 0.0
        if self.route and 0 <= self.index < len(self.route.waypoints):
            cur_wp = self.route.waypoints[self.index]
            cur_label = cur_wp.label
            if self.index > 0:
                prev_wp = self.route.waypoints[self.index - 1]
                segment_length = self._euclid_xy(prev_wp.pose, cur_wp.pose)

        return {
            "status": self.status.name,
            "gpt_test_mode": self.gpt_test_mode,
            "active_waypoint_index": int(self.index),
            "route_version": int(self.route_version),
            "active_waypoint_label": cur_label,
            "segment_length_m": float(segment_length),
            "avoid_count": self.current_avoidance_attempts(),
            "avoid_plan_sequence": self.avoid_plan_sequence,
            "avoid_phase": ('active' if self.avoid_active else
                            'completed' if self.avoid_completed else 'cancelled'),
            "avoid_selected_side": self.avoid_selected_side,
            "avoid_selected_offset_m": self.avoid_selected_offset_m,
            "avoid_plan_version": self.avoid_plan_version,
            "avoid_plan_index": self.avoid_plan_index,
            "reason": str(self.last_stagnation_reason),
            "front_blocked": bool(self._hint_front_blocked_majority),
            "left_offset_m": float(self._hint_left_offset_median),
            "right_offset_m": float(self._hint_right_offset_median),
            "front_clearance_m": float(self._hint_front_clearance_latest),
            **self._obstacle_display_state(),
        }

    def _obstacle_display_state(self) -> dict:
        """採用中の分類と実際の制御状態を同一heartbeatに載せる。表示は制御判断に使わない。"""
        now = time.time()
        started = (self._reroute_stop_since if self.status == FollowerStatus.WAITING_REROUTE
                   else self._advice_stop_since)
        queue = self._signal_queue_following or math.isfinite(self._signal_queue_stop_ahead_distance())
        short_retry = self._obstacle_retry_pending and self._obstacle_retry_after_avoidance
        if short_retry:
            started = self._obstacle_retry_since
        remaining = -1.0
        if started is not None:
            deadline = self.obstacle_wait_until
            if deadline is None:
                deadline = started + (self.avoidance_retry_wait_sec if short_retry else
                                      self.max_obstacle_wait_sec)
            remaining = max(0.0, deadline-now)
        phase = 'none'
        if self.status == FollowerStatus.AVOIDING and self.avoid_active:
            phase = 'avoiding'
        elif self.status == FollowerStatus.WAITING_REROUTE:
            phase = 'replanning'
            if self.reroute_wait_deadline is not None:
                remaining = max(0.0, self.reroute_wait_deadline-now)
        elif self._obstacle_retry_pending:
            if not self._advice_hint_fresh() or not self._get_hint_snapshot()[3]:
                phase = 'sensor_wait'
            elif self.last_stagnation_reason == 'no_space':
                phase = 'no_space'
            else:
                phase = 'retry_wait'
        elif self.status == FollowerStatus.STAGNATION_DETECTED:
            phase = 'classifying'
            if started is not None:
                remaining = max(0.0, started+self.advice_wait_limit_sec-now)
        elif self.status == FollowerStatus.WAITING_OBSTACLE:
            phase = 'queue_hold' if self.last_stagnation_reason == 'signal_queue_blocked' else 'waiting'
        elif self.last_stagnation_reason == 'no_space' and self.status == FollowerStatus.RUNNING:
            phase = 'no_space'
        observed = self._obstacle_observation
        if self._obstacle_observation_context != (self.route_version, self.index) or phase == 'none':
            observed = ('', -1.0, '')
        if phase in ('waiting', 'retry_wait', 'sensor_wait', 'no_space') and not observed[0]:
            observed = ('unknown', -1.0, self._advice_failure_reason or self.last_stagnation_reason)
        if phase == 'queue_hold':
            remaining = -1.0
        if self._recovery_active:
            phase = 'recovery_returning' if self._recovery_returning else 'recovery_executing'
            remaining = -1.0
            if self._recovery_local_wait_since is not None:
                phase = 'recovery_local_wait'
                remaining = max(0., self._recovery_local_wait_since+self.avoidance_retry_wait_sec-now)
            elif self.avoid_subgoals and self.avoid_subgoals[0][0].startswith('recovery_local_'):
                phase = 'recovery_local_avoiding'
        elif self._recovery_required:
            phase = ('recovery_planning' if self._advice_inflight else
                     'recovery_plan_ready' if self._recovery_pending_plan is not None else 'recovery_wait')
            deadline = (self._advice_request_time+self.recovery_reply_timeout_sec if self._advice_inflight else
                        self._recovery_execute_not_before if self._recovery_execute_not_before is not None else
                        self._recovery_next_call)
            remaining = max(0., deadline-now)
        if phase == 'none':
            remaining = -1.0
        return {'obstacle_class': observed[0], 'obstacle_confidence': observed[1],
                'obstacle_rationale': observed[2], 'obstacle_phase': phase,
                'obstacle_wait_remaining_sec': remaining,
                'obstacle_stop_elapsed_sec': max(0.0, now-started) if started is not None else 0.0,
                'obstacle_signal_queue': queue and phase != 'none'}

    def get_current_waypoint_label(self) -> str:
        """現在追従中のウェイポイントラベルを返す。"""
        if self.route and 0 <= self.index < len(self.route.waypoints):
            return self.route.waypoints[self.index].label
        return ""

    def current_avoidance_attempts(self) -> int:
        wp = self.get_current_waypoint()
        if wp and wp.task_a_edge:
            episode = self._task_a_episode
            return episode.attempts if episode and episode.edge == wp.task_a_edge else 0
        return self.avoid_attempt_count

    def get_current_waypoint(self) -> Optional[Waypoint]:
        """現在追従中のウェイポイントを返す。"""
        if self.route and 0 <= self.index < len(self.route.waypoints):
            return self.route.waypoints[self.index]
        return None

    def get_current_pose(self) -> Optional[Pose]:
        """現在の自己位置（Pose）を返す。"""
        return self.current_pose

    def get_hint_front_blocked(self) -> bool:
        """直近Hintで前方が塞がれているかを返す。"""
        with self._hint_lock:
            return bool(self._hint_front_blocked_majority)

    # ========================= L字回避復帰支援 =========================
    def _project_point_to_segment(
        self, p: Pose, a: Pose, b: Pose
    ) -> Tuple[float, float, float]:
        """点pを線分abへ射影し、範囲内にクランプした点と距離を返す。"""
        ax = float(a.x)
        ay = float(a.y)
        bx = float(b.x)
        by = float(b.y)
        px = float(p.x)
        py = float(p.y)

        vx = bx - ax
        vy = by - ay
        seg_len_sq = vx * vx + vy * vy
        if seg_len_sq <= 1e-9:
            dist = math.hypot(px - ax, py - ay)
            return ax, ay, dist

        t = ((px - ax) * vx + (py - ay) * vy) / seg_len_sq
        t = max(0.0, min(1.0, t))
        proj_x = ax + vx * t
        proj_y = ay + vy * t
        dist = math.hypot(px - proj_x, py - proj_y)
        return proj_x, proj_y, dist

    def validate_rejoin_parameters(self) -> Tuple[int, float]:
        """復帰探索の点数・累積経路長の上限を検査する。0はスキップを無効にする。"""
        count = self.avoid_rejoin_max_waypoints
        if isinstance(count, bool) or not isinstance(count, int) or count < 0:
            raise ValueError('avoid_rejoin_max_waypoints は0以上の整数が必要です')
        try:
            distance = float(self.avoid_rejoin_max_distance_m)
        except (TypeError, ValueError) as error:
            raise ValueError('avoid_rejoin_max_distance_m は0以上の有限値が必要です') from error
        if not math.isfinite(distance) or distance < 0.0:
            raise ValueError('avoid_rejoin_max_distance_m は0以上の有限値が必要です')
        return count, distance

    def _decide_rejoin_index_after_avoidance(
        self, p2: Pose, route: Route, index: int
    ) -> int:
        """現在WPから点数・累積経路長で制限した前方区間だけを探索する。"""
        waypoints = route.waypoints
        if not waypoints:
            return index

        n = len(waypoints)
        base_index = max(0, min(index, n - 1))
        if base_index >= n - 1:
            return n - 1
        try:
            max_waypoints, max_distance = self.validate_rejoin_parameters()
        except ValueError as error:
            self.log(f'[FollowerCore] Invalid rejoin settings: {error}; keep index={base_index}')
            return base_index
        if (max_waypoints == 0 or max_distance == 0.0
                or not all(math.isfinite(v) for v in (p2.x, p2.y, p2.yaw))):
            return base_index

        end_index = base_index
        distance = 0.0
        for i in range(base_index, min(base_index + max_waypoints, n - 1)):
            if (waypoints[base_index].task_a_edge
                    and waypoints[i+1].task_a_edge != waypoints[base_index].task_a_edge):
                break
            a, b = waypoints[i].pose, waypoints[i + 1].pose
            length = math.hypot(b.x - a.x, b.y - a.y)
            if not math.isfinite(length) or distance + length > max_distance + 1e-9:
                break
            distance += length
            end_index = i + 1
        if end_index == base_index:
            return base_index

        e_x = 0.0
        e_y = 0.0
        for seg_index in range(base_index, end_index):
            seg_dx = waypoints[seg_index + 1].pose.x - waypoints[seg_index].pose.x
            seg_dy = waypoints[seg_index + 1].pose.y - waypoints[seg_index].pose.y
            seg_len = math.hypot(seg_dx, seg_dy)
            if seg_len > 1e-6:
                e_x = seg_dx / seg_len
                e_y = seg_dy / seg_len
                break

        if abs(e_x) < 1e-9 and abs(e_y) < 1e-9:
            # 非ゼロ長の区間がなければ、現在姿勢のyawを使用する。
            e_x = math.cos(p2.yaw)
            e_y = math.sin(p2.yaw)

        best_segment: Optional[int] = None
        best_distance = float("inf")

        for i in range(base_index, end_index):
            a, b = waypoints[i].pose, waypoints[i + 1].pose
            # 近接した復路など、現在の進行区間に対して逆向きの区間を除外する。
            if (b.x - a.x) * e_x + (b.y - a.y) * e_y < -1e-9:
                continue
            proj_x, proj_y, dist = self._project_point_to_segment(
                p2, waypoints[i].pose, waypoints[i + 1].pose
            )
            vec_x = proj_x - p2.x
            vec_y = proj_y - p2.y
            s_i = vec_x * e_x + vec_y * e_y
            if s_i < -0.1:
                continue
            if dist < best_distance:
                best_distance = dist
                best_segment = i

        if best_segment is None:
            j_base = base_index
        else:
            j_base = min(best_segment + 1, n - 1)

        rejoin_index = j_base
        for s in range(base_index, j_base + 1):
            wp = waypoints[s]
            if wp.line_stop or wp.signal_stop:
                rejoin_index = s
                break

        return rejoin_index
