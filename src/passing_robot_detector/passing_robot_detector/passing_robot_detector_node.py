# -*- coding: utf-8 -*-
"""選択課題E（すれ違いロボットの認識）のためのすれ違い検知・報告ノード.

URG の `/scan` で自車の横を通過した物体を検知し、通過前後のカメラ画像を外部 CLI の
AI エージェントへ渡してロボットかどうかとナンバーを判定させる。評価区間に入ってから
最初にロボットと判定した候補のナンバーを、画面とスピーカーで報告する。

本ノードは購読と報告だけを行い、速度指令・走行許可・経路には一切出力しない。CLI・音声・
画面のいずれが失敗しても走行系へ影響しない。
"""

from collections import deque
from dataclasses import fields
from pathlib import Path
from typing import Deque, Dict, List, Optional, Tuple
import json
import math
import os
import shutil
import tempfile
import threading
import time
import uuid

import cv2
import numpy as np

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from tc_route_msgs.msg import AvoidanceStatus, FollowerState

from avoidance_advisor.cli_core import STATUS_DONE, CliConfig, CliInvocation, CliRunner
from passing_robot_detector.judge_core import (BackendSelector, CliBackend,
                                               CLASSIFICATION_INSTRUCTIONS,
                                               CLASSIFICATION_INSTRUCTIONS_FILE,
                                               DEFAULT_CODEX_COMMAND,
                                               Judgement, PROMPT_PLACEHOLDER, SectionGate,
                                               build_prompt,
                                               choose_report, frame_window, is_target_event,
                                               marker_column, parse_response, ready_stamp,
                                               select_frames, speech_text)
from passing_robot_detector.passing_core import (DetectorConfig, PassingDetector,
                                                 PassingEvent, scan_to_body_points,
                                                 segment_points)

# 回避状態のうち、回避を実行中とみなす phase。
AVOIDING_PHASES = ('selected', 'active')

STATE_WAITING_SECTION = 'waiting_section'
STATE_ACTIVE = 'active'
STATE_REPORTED = 'reported'


def _stamp(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _encode(image: np.ndarray) -> bytes:
    return cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()


def image_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """sensor_msgs/Image を BGR 画像へ変換する. 未対応の形式は None を返す."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    encoding = msg.encoding.lower()
    try:
        if encoding in ('yuv422_yuy2', 'yuyv', 'yuv422'):
            return cv2.cvtColor(data.reshape(msg.height, msg.width, 2),
                                cv2.COLOR_YUV2BGR_YUYV)
        if encoding == 'bgr8':
            return data.reshape(msg.height, msg.width, 3).copy()
        if encoding == 'rgb8':
            return cv2.cvtColor(data.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        if encoding == 'mono8':
            return cv2.cvtColor(data.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    except ValueError:
        return None
    return None


class SpeechWorker:
    """読み上げを専用スレッドで行う. 失敗しても呼び出し側へ例外を返さない."""

    def __init__(self, node: Node, device: str) -> None:
        self._logger = node.get_logger()
        self._backend = None
        self._queue: Deque[str] = deque()
        self._cond = threading.Condition()
        try:
            from robot_voice.audio_player import OpenJTalkBackend
            backend = OpenJTalkBackend(device=device)
            if backend.error:
                self._logger.warn(f'音声出力を使えません: {backend.error}')
            else:
                self._backend = backend
        except Exception as error:  # noqa: BLE001  音声は付帯機能のため起動を止めない
            self._logger.warn(f'音声出力を初期化できません: {error}')
        threading.Thread(target=self._work, daemon=True).start()

    @property
    def ready(self) -> bool:
        return self._backend is not None

    def say(self, text: str) -> None:
        with self._cond:
            self._queue.append(text)
            self._cond.notify()

    def _work(self) -> None:
        while True:
            with self._cond:
                while not self._queue:
                    self._cond.wait()
                text = self._queue.popleft()
            if self._backend is None:
                continue
            try:
                cancel = threading.Event()
                self._backend.play(self._backend.synthesize(text, cancel), cancel)
            except Exception as error:  # noqa: BLE001
                self._logger.warn(f'読み上げに失敗しました: {error}')


class DisplayWindow:
    """報告を表示する OpenCV ウィンドウ. 表示できない環境では何もしない."""

    def __init__(self, node: Node, enabled: bool) -> None:
        self._lock = threading.Lock()
        self._status = 'starting'
        self._number = ''
        self._sheet: Optional[np.ndarray] = None
        self._enabled = enabled and bool(os.environ.get('DISPLAY') or
                                         os.environ.get('WAYLAND_DISPLAY'))
        if enabled and not self._enabled:
            node.get_logger().warn('表示先がないため、報告画面を表示しません')
        if self._enabled:
            threading.Thread(target=self._work, daemon=True).start()

    def update(self, status: str, number: Optional[str] = None,
               sheet: Optional[np.ndarray] = None) -> None:
        with self._lock:
            self._status = status
            if number is not None:
                self._number = number
            if sheet is not None or number == '':
                self._sheet = sheet

    def compose(self) -> np.ndarray:
        """表示画像を作る. OpenCV は日本語を描けないため英数字で表示する."""
        with self._lock:
            status, number, sheet = self._status, self._number, self._sheet
        header = np.full((200, 1280, 3), 255, np.uint8)
        cv2.putText(header, f'Task E: {status}', (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2,
                    (60, 60, 60), 2)
        if number:
            cv2.putText(header, f'PASSED ROBOT No. {number}', (20, 160),
                        cv2.FONT_HERSHEY_SIMPLEX, 3.0, (0, 0, 200), 7)
        if sheet is None:
            return header
        scale = 1280.0 / sheet.shape[1]
        body = cv2.resize(sheet, (1280, int(sheet.shape[0] * scale)))
        return np.vstack([header, body])

    def _work(self) -> None:
        name = 'passing_robot_detector'
        try:
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
            while True:
                cv2.imshow(name, self.compose())
                cv2.waitKey(200)
        except cv2.error:
            return


class PassingRobotDetectorNode(Node):
    """すれ違いを検知し、AI 判定の結果を報告するノード."""

    def __init__(self) -> None:
        super().__init__('passing_robot_detector')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/ypspur_ros/odom')
        self.declare_parameter('image_topic', '/usb_cam/image_raw')
        self.declare_parameter('follower_state_topic', '/follower_state')
        self.declare_parameter('avoidance_status_topic', '/avoidance_status')
        # 評価区間の開始とみなす目標ウェイポイント番号。往路の横断歩道（E07）を渡り切った先。
        self.declare_parameter('section_start_wp_index', 1150)
        # false なら起動直後から区間内として扱う（記録の再生や単体確認用）。
        self.declare_parameter('require_section', True)
        self.declare_parameter('include_avoidance_overtake', True)
        self.declare_parameter('overtake_max_lateral_m', 1.5)
        self.declare_parameter('camera_hfov_deg', 70.0)
        self.declare_parameter('image_buffer_sec', 20.0)
        # 主の CLI のコマンド列。`{prompt}` を要求文、`{images}` を画像引数の列へ置換する。
        self.declare_parameter('cli_command',
                               list(DEFAULT_CODEX_COMMAND))
        # 画像 1 枚ごとの引数の書式。`{path}` を画像の絶対パスへ置換する。空なら
        # 引数で添付せず、作業ディレクトリの画像を開くよう要求文で指示する。
        self.declare_parameter('cli_image_arg', '--image={path}')
        # 主の CLI が失敗した場合に使う予備の CLI。先頭要素が空文字列なら予備を使わない。
        self.declare_parameter('fallback_cli_command',
                               ['claude', '-p', PROMPT_PLACEHOLDER, '--output-format', 'text',
                                '--allowedTools', 'Read'])
        self.declare_parameter('fallback_cli_image_arg', '')
        # この回数続けて失敗した CLI は後回しにする。
        self.declare_parameter('cli_demote_after_failures', 2)
        self.declare_parameter('cli_timeout_sec', 90.0)
        self.declare_parameter('cli_max_attempts', 2)
        # 作業ディレクトリの親。空ならシステムの一時ディレクトリ配下を使う。
        self.declare_parameter('workspace_root', '')
        self.declare_parameter('max_events_per_request', 3)
        self.declare_parameter('min_robot_confidence', 0.5)
        self.declare_parameter('audio_enabled', True)
        self.declare_parameter('audio_device', 'default')
        self.declare_parameter('speech_repeat', 2)
        self.declare_parameter('show_window', True)
        for item in fields(DetectorConfig):
            self.declare_parameter(f'detector.{item.name}', item.default)

        detector_config = DetectorConfig(**{
            item.name: type(item.default)(self.get_parameter(f'detector.{item.name}').value)
            for item in fields(DetectorConfig)})
        self._detector = PassingDetector(detector_config)
        self._gate = SectionGate(int(self.get_parameter('section_start_wp_index').value))
        if not self.get_parameter('require_section').value:
            self._gate.force(True)
        self._hfov = float(self.get_parameter('camera_hfov_deg').value)
        self._image_buffer_sec = float(self.get_parameter('image_buffer_sec').value)
        self._cli_timeout = float(self.get_parameter('cli_timeout_sec').value)
        self._cli_max_attempts = int(self.get_parameter('cli_max_attempts').value)
        root = str(self.get_parameter('workspace_root').value)
        self._workspace_root = (Path(root) if root else
                                Path(tempfile.gettempdir()) / 'passing_robot_detector')
        self._workspace_root.mkdir(parents=True, exist_ok=True)
        self._max_batch = max(1, int(self.get_parameter('max_events_per_request').value))
        self._min_confidence = float(self.get_parameter('min_robot_confidence').value)
        self._speech_repeat = int(self.get_parameter('speech_repeat').value)

        self._odom: Deque[Tuple[float, float, float, float]] = deque(maxlen=200)
        self._images: Deque[Tuple[float, Image]] = deque()
        self._avoidance: Deque[Tuple[float, str, str]] = deque(maxlen=400)
        self._pending: List[PassingEvent] = []
        self._ready: List[Tuple[PassingEvent, Dict[str, object]]] = []
        self._judgements: Dict[str, Optional[Judgement]] = {}
        self._judgement_blocked = False
        self._invocation: Optional[CliInvocation] = None
        self._in_flight: List[Tuple[PassingEvent, Dict[str, object]]] = []
        self._plan: List[CliBackend] = []
        self._attempt = 0
        self._request_files: Dict[str, bytes] = {}
        self._request_listing: Dict[str, List[Tuple[str, str]]] = {}
        self._backend: Optional[CliBackend] = None
        self._reported: Optional[Tuple[PassingEvent, Judgement]] = None
        self._last_scan_stamp = 0.0
        self._last_image_stamp = 0.0
        self._selector = BackendSelector(
            self._load_backends(), int(self.get_parameter('cli_demote_after_failures').value))

        self._speech = SpeechWorker(self, str(self.get_parameter('audio_device').value)) \
            if self.get_parameter('audio_enabled').value else None
        self._display = DisplayWindow(self, bool(self.get_parameter('show_window').value))

        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self._status_pub = self.create_publisher(String, '~/status', 10)
        self._events_pub = self.create_publisher(String, '~/events', 50)
        self._report_pub = self.create_publisher(String, '~/report', latched)
        self._report_image_pub = self.create_publisher(Image, '~/report_image', latched)

        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._on_odom, qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self._on_image, qos_profile_sensor_data)
        self.create_subscription(FollowerState, self.get_parameter('follower_state_topic').value,
                                 self._on_follower, 10)
        self.create_subscription(AvoidanceStatus,
                                 self.get_parameter('avoidance_status_topic').value,
                                 self._on_avoidance, 10)
        self.create_subscription(String, '~/command', self._on_command, 10)
        self.create_timer(0.2, self._tick)
        self.create_timer(1.0, self._publish_status)

        self.get_logger().info(
            f'すれ違い検知を開始しました（区間開始 WP{self._gate.start_index}、'
            f'区間判定 {"有効" if self.get_parameter("require_section").value else "無効"}、'
            f'音声 {"可" if self._speech and self._speech.ready else "不可"}）')

    def _load_backends(self) -> List[CliBackend]:
        """主と予備の CLI を読み込む. 実行ファイルが見つからない CLI は使わない."""
        backends = []
        for prefix, name in (('', 'primary'), ('fallback_', 'fallback')):
            command = [str(part) for part in (
                self.get_parameter(f'{prefix}cli_command').value or [])]
            if not command or not command[0]:
                continue
            if shutil.which(command[0]) is None:
                self.get_logger().warn(
                    f'AI 判定の CLI `{command[0]}` が見つからないため使いません（{name}）')
                continue
            backends.append(CliBackend(f'{name}:{command[0]}', tuple(command),
                                       str(self.get_parameter(f'{prefix}cli_image_arg').value)))
        if not backends:
            self.get_logger().error('使える AI 判定の CLI がありません。検知だけを行います')
        else:
            self.get_logger().info(
                'AI 判定の CLI: ' + ' → '.join(backend.name for backend in backends))
        return backends

    # ------------------------------------------------------------------ 購読
    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._odom.append((_stamp(msg.header), msg.pose.pose.position.x,
                           msg.pose.pose.position.y, yaw))

    def _pose_at(self, stamp: float) -> Optional[Tuple[float, float, float]]:
        if not self._odom:
            return None
        best = min(self._odom, key=lambda item: abs(item[0] - stamp))
        if abs(best[0] - stamp) > 0.5:
            return None
        return best[1], best[2], best[3]

    def _on_image(self, msg: Image) -> None:
        stamp = _stamp(msg.header)
        self._last_image_stamp = stamp
        self._images.append((stamp, msg))
        while self._images and stamp - self._images[0][0] > self._image_buffer_sec:
            self._images.popleft()

    def _on_follower(self, msg: FollowerState) -> None:
        if self._gate.update(msg.active_waypoint_label):
            self.get_logger().info(
                f'評価区間に入りました（目標 {msg.active_waypoint_label}）。すれ違いの判定を開始します')

    def _on_avoidance(self, msg: AvoidanceStatus) -> None:
        self._avoidance.append((_stamp(msg.header), msg.phase, msg.side))

    def _avoiding_side(self, stamp: float) -> Optional[str]:
        """指定時刻に回避中なら回避方向を返す. 前後 1 秒以内の状態を参照する."""
        near = [item for item in self._avoidance if abs(item[0] - stamp) <= 1.0]
        if not near:
            return None
        _, phase, side = min(near, key=lambda item: abs(item[0] - stamp))
        return side if phase in AVOIDING_PHASES else None

    def _on_command(self, msg: String) -> None:
        command = msg.data.strip()
        if command == 'reset':
            self._reset_report()
            self.get_logger().info('報告を取り消し、すれ違いの判定をやり直します')
        elif command == 'arm':
            self._gate.force(True)
            self.get_logger().info('操作者の指示で評価区間内として扱います')
        elif command == 'disarm':
            self._gate.force(False)
            self._clear_judging()
            self.get_logger().info('操作者の指示で評価区間外として扱います')
        elif command == 'test_voice' and self._speech is not None:
            self._speech.say(speech_text('123'))
        elif command == 'repeat' and self._reported is not None:
            self._announce(self._reported[1])
        else:
            self.get_logger().warn(f'未対応のコマンドです: {command}')

    def _reset_report(self) -> None:
        self._reported = None
        self._judgement_blocked = False
        self._clear_judging()
        self._display.update('active', number='')

    def _clear_judging(self) -> None:
        invocation, self._invocation = self._invocation, None
        if invocation is not None:
            invocation.cancel()
        self._pending.clear()
        self._ready.clear()
        self._judgements.clear()
        self._in_flight.clear()
        self._request_files.clear()
        self._request_listing.clear()
        self._detector.reset()

    def _on_scan(self, msg: LaserScan) -> None:
        stamp = _stamp(msg.header)
        if stamp < self._last_scan_stamp - 1.0:
            # 記録の再生をやり直した場合など、時刻が戻ったら追跡を捨てる。
            self._detector.reset()
            self._odom.clear()
            self._images.clear()
        self._last_scan_stamp = stamp
        pose = self._pose_at(stamp)
        if pose is None:
            return
        config = self._detector.config
        x, y, r = scan_to_body_points(msg.ranges, msg.angle_min, msg.angle_increment, config)
        for event in self._detector.update(stamp, segment_points(x, y, r, config), pose):
            self._on_event(event)

    # ------------------------------------------------------------------ 判定
    def _on_event(self, event: PassingEvent) -> None:
        avoiding = self._avoiding_side(event.stamp)
        target = (
            self._gate.active and self._reported is None and not self._judgement_blocked
            and is_target_event(
                event, avoiding if self.get_parameter('include_avoidance_overtake').value else None,
                float(self.get_parameter('overtake_max_lateral_m').value)))
        record = dict(type='detected', event_id=event.event_id, kind=event.kind,
                      side=event.side, lateral_m=round(event.lateral_m, 2),
                      object_speed_mps=round(event.object_speed_mps, 2),
                      width_m=round(event.width_m, 2), stamp=event.stamp,
                      avoiding=avoiding, section_active=self._gate.active, target=target)
        self._events_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        if target:
            self.get_logger().info(
                f'すれ違い候補 {event.event_id}: {event.kind} {event.side} '
                f'横{event.lateral_m:.1f}m 対地{event.object_speed_mps:+.1f}m/s')
            self._pending.append(event)
        else:
            self.get_logger().debug(f'対象外のすれ違い {event.event_id}: {record}')

    def _tick(self) -> None:
        # 判定の時計は受信したセンサの時刻とする。記録の再生でも記録時の時刻関係が保たれる。
        # URG が途絶しても保留中の候補を進められるよう、画像の時刻も使う。
        now = max(self._last_scan_stamp, self._last_image_stamp)
        still = []
        for event in self._pending:
            if now >= ready_stamp(event):
                self._ready.append((event, self._collect_frames(event)))
            else:
                still.append(event)
        self._pending = still
        self._poll_invocation()
        if (self._invocation is None and self._gate.active and self._reported is None
                and not self._judgement_blocked):
            self._advance_judging()
        self._display.update(self._state_label())

    def _advance_judging(self) -> None:
        """先行候補の画像と判定がそろってから、通過時刻順に報告を確定する."""
        self._ready.sort(key=lambda item: item[0].stamp)
        pending_stamp = min((event.stamp for event in self._pending), default=math.inf)
        while self._ready and self._ready[0][0].stamp < pending_stamp:
            event, data = self._ready[0]
            if event.event_id not in self._judgements:
                batch = []
                for item in self._ready:
                    candidate = item[0]
                    if (len(batch) >= self._max_batch or candidate.stamp >= pending_stamp
                            or candidate.event_id in self._judgements):
                        break
                    batch.append(item)
                del self._ready[:len(batch)]
                self._start_request(batch)
                return
            self._ready.pop(0)
            judgement = self._judgements.pop(event.event_id)
            if judgement is None:
                self._judgement_blocked = True
                self._pending.clear()
                self._ready.clear()
                self._judgements.clear()
                self.get_logger().error(
                    f'先行候補 {event.event_id} は判定不能です。reset まで報告を保留します')
                return
            if choose_report([event], {event.event_id: judgement}, self._min_confidence):
                self._report(event, judgement, data['frames'])
                return

    def _collect_frames(self, event: PassingEvent) -> Dict[str, object]:
        """候補の画像を選び、物体の方位と距離を添えて返す."""
        track = self._detector.track(event.track_id)
        start, end = frame_window(event.kind)
        images = [(stamp, msg) for stamp, msg in self._images
                  if event.stamp + start <= stamp <= event.stamp + end]
        located = {}
        for stamp, _ in images:
            bearing = distance = None
            if track is not None:
                obs = min(track.observations, key=lambda o: abs(o.stamp - stamp))
                if abs(obs.stamp - stamp) <= 0.3:
                    bearing, distance = obs.bearing_rad, obs.distance_m
            located[stamp] = (bearing, distance)
        chosen = select_frames([(stamp, *located[stamp]) for stamp, _ in images], self._hfov)
        frames = []
        for stamp, msg in images:
            if stamp not in chosen:
                continue
            image = image_to_bgr(msg)
            if image is None:
                continue
            bearing, distance = located[stamp]
            column = (marker_column(bearing, image.shape[1], self._hfov)
                      if bearing is not None else None)
            frames.append((stamp, stamp - event.stamp, image, column, distance))
        return dict(frames=frames)

    def _start_request(self, batch: List[Tuple[PassingEvent, Dict[str, object]]]) -> None:
        """候補の画像と説明を作り、AI 判定を開始する."""
        files: Dict[str, bytes] = {}
        listing: Dict[str, List[Tuple[str, str]]] = {}
        for event, data in batch:
            listing[event.event_id] = []
            frames = data['frames']
            if not frames:
                self._judgements[event.event_id] = None
                continue
            # 拡大画像は物体が近い 2 枚だけ作る。画像が多いほど AI の応答が遅くなるため。
            nearest = sorted(frames, key=lambda f: f[4] if f[4] is not None else math.inf)[:2]
            for stamp, offset, image, column, distance in frames:
                annotated = image.copy()
                if column is not None:
                    cv2.line(annotated, (column, 0), (column, annotated.shape[0] - 1),
                             (0, 255, 255), 1)
                when = '通過前' if offset < 0 else '通過後'
                about = f'、物体まで約{distance:.1f} m' if distance is not None else ''
                name = f'{event.event_id}_{offset:+.1f}s.jpg'
                files[name] = _encode(annotated)
                listing[event.event_id].append(
                    (name, f'{when} {abs(offset):.1f} 秒の全体画像{about}'))
                if not any(stamp == f[0] for f in nearest):
                    continue
                # ナンバー板は地上 0.2 m 以上の車体前面にあり、近い物体では画像の下半分に写る。
                height, width = image.shape[:2]
                center = column if column is not None else width // 2
                left = int(min(max(center - width // 4, 0), width - width // 2))
                crop = cv2.resize(image[height // 2:, left:left + width // 2], None,
                                  fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
                crop_name = f'{event.event_id}_{offset:+.1f}s_zoom.jpg'
                files[crop_name] = _encode(crop)
                listing[event.event_id].append(
                    (crop_name, f'{when} {abs(offset):.1f} 秒の黄色線付近・画像下半分を2倍に拡大'))
        self._in_flight = batch
        self._request_files = files
        self._request_listing = listing
        self._plan = self._selector.plan(self._cli_max_attempts)
        self._attempt = 0
        if not self._plan or not self._unjudged_events():
            self.get_logger().error(
                f'候補 {", ".join(e.event_id for e, _ in batch)} の画像または判定手段がありません')
            self._finish_batch()
            return
        self._start_attempt()

    def _unjudged_events(self) -> List[PassingEvent]:
        return [event for event, _ in self._in_flight if event.event_id not in self._judgements]

    def _finish_batch(self) -> None:
        for event in self._unjudged_events():
            self._judgements[event.event_id] = None
        self._ready.extend(self._in_flight)
        self._in_flight = []
        self._request_files.clear()
        self._request_listing.clear()

    def _start_attempt(self) -> None:
        """判定の計画のうち、次の CLI を起動する."""
        backend = self._plan[self._attempt]
        self._attempt += 1
        events = self._unjudged_events()
        files = {name: self._request_files[name] for event in events
                 for name, _ in self._request_listing[event.event_id]}
        request_id = time.strftime('%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:6]
        workspace = self._workspace_root / request_id
        prompt = build_prompt(events, self._request_listing, backend.attach_images)
        image_count = len(files)
        command = backend.build(prompt, [str(workspace / name) for name in files])
        files[CLASSIFICATION_INSTRUCTIONS_FILE] = CLASSIFICATION_INSTRUCTIONS
        runner = CliRunner(CliConfig(command=command, timeout_sec=self._cli_timeout,
                                     workspace_root=self._workspace_root))
        self._backend = backend
        self._invocation = runner.start(prompt, files=files,
                                        request_id=request_id)
        self.get_logger().info(
            f'AI 判定を要求しました（{", ".join(e.event_id for e in events)}、'
            f'{backend.name}、画像{image_count}枚、'
            f'試行{self._attempt}/{len(self._plan)}、作業 {workspace}）')

    def _poll_invocation(self) -> None:
        invocation = self._invocation
        if invocation is None or not invocation.finished:
            return
        self._invocation = None
        events = self._unjudged_events()
        result = invocation.result
        judgements = (parse_response(result.stdout, [e.event_id for e in events])
                      if result.status == STATUS_DONE else {})
        (invocation.workspace / 'response.txt').write_text(
            f'status={result.status} elapsed={result.elapsed_s:.1f}s\n--- stdout\n'
            f'{result.stdout}\n--- stderr\n{result.stderr}', encoding='utf-8')
        self._selector.report(self._backend, len(judgements) == len(events))
        for event in events:
            judgement = judgements.get(event.event_id)
            if judgement is None:
                continue
            self._judgements[event.event_id] = judgement
            self.get_logger().info(
                f'AI 判定 {event.event_id}: ロボット={judgement.is_robot} '
                f'番号={judgement.number} 確信度={judgement.confidence:.2f}'
                f'/{judgement.number_confidence:.2f} '
                f'({self._backend.name} {result.elapsed_s:.1f}s) {judgement.note}')
            record = dict(type='judged', event_id=event.event_id, is_robot=judgement.is_robot,
                          number=judgement.number, confidence=judgement.confidence,
                          number_confidence=judgement.number_confidence,
                          note=judgement.note, elapsed_s=round(result.elapsed_s, 1))
            self._events_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        missing = self._unjudged_events()
        if missing and self._attempt < len(self._plan):
            self.get_logger().warn(
                f'候補 {", ".join(e.event_id for e in missing)} の判定がありません'
                f'（{self._backend.name}、{result.status}、{result.elapsed_s:.1f}s）。'
                f'{self._plan[self._attempt].name} で再試行します')
            self._start_attempt()
            return
        self._finish_batch()

    def _report(self, event: PassingEvent, judgement: Judgement, frames: list) -> None:
        self._reported = (event, judgement)
        self._pending = []
        self._ready = []
        self._judgements.clear()
        number = judgement.number or '???'
        sheet = None
        if frames:
            tiles = [cv2.resize(image, (640, 480)) for _, _, image, _, _ in frames]
            while len(tiles) < 4:
                tiles.append(np.zeros((480, 640, 3), np.uint8))
            sheet = np.vstack([np.hstack(tiles[0:2]), np.hstack(tiles[2:4])])
            message = Image()
            message.header.stamp = self.get_clock().now().to_msg()
            message.height, message.width = sheet.shape[:2]
            message.encoding = 'bgr8'
            message.step = sheet.shape[1] * 3
            message.data = sheet.tobytes()
            self._report_image_pub.publish(message)
        self._display.update('REPORTED', number=number, sheet=sheet)
        payload = dict(event_id=event.event_id, number=judgement.number, kind=event.kind,
                       side=event.side, lateral_m=round(event.lateral_m, 2),
                       confidence=judgement.confidence,
                       number_confidence=judgement.number_confidence, note=judgement.note,
                       passed_stamp=event.stamp)
        self._report_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.get_logger().info(f'すれ違ったロボットを報告します: ナンバー {number}（{event.event_id}）')
        self._announce(judgement)

    def _announce(self, judgement: Judgement) -> None:
        if self._speech is None:
            return
        for _ in range(max(1, self._speech_repeat)):
            self._speech.say(speech_text(judgement.number))

    def _state_label(self) -> str:
        if self._reported is not None:
            return STATE_REPORTED
        if not self._gate.active:
            return STATE_WAITING_SECTION
        if self._judgement_blocked:
            return 'judgement_blocked'
        busy = ' (AI judging)' if self._invocation is not None else ''
        return STATE_ACTIVE + busy

    def _publish_status(self) -> None:
        status = dict(state=self._state_label(), section_active=self._gate.active,
                      follower_label=self._gate.last_label,
                      pending=len(self._pending), ready=len(self._ready),
                      ai_busy=self._invocation is not None,
                      tracks=len(self._detector.active_tracks),
                      images=len(self._images), speech_ready=bool(self._speech and
                                                                  self._speech.ready),
                      reported=None if self._reported is None else dict(
                          event_id=self._reported[0].event_id,
                          number=self._reported[1].number))
        self._status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))

    def destroy_node(self) -> None:
        if self._invocation is not None:
            self._invocation.cancel()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PassingRobotDetectorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
