"""常設の走行操作と、独立した試験用手動入力ウィジェット。

ROSへの操作要求はシグナルで通知し、表示部品はpublisherを持たない。
"""

from __future__ import annotations

import math
from datetime import datetime
from typing import Optional

from PyQt5 import QtCore, QtWidgets

from robot_console.core.snapshot_model import ManualControlsView

TAB_TITLE_SIGNAL = '信号'
TAB_TITLE_ROAD_BLOCKED = '経路封鎖'
TAB_TITLE_OBSTACLE_HINT = '障害物'
TAB_TITLE_FRAME_IMAGE = '静止画'

SIG_RECOG_GO = 1
SIG_RECOG_STOP = 2


def _format_timestamp(value: Optional[datetime]) -> str:
    if value is None:
        return '未送信'
    return value.strftime('%H:%M:%S')


class ManualOpsCard(QtWidgets.QGroupBox):
    """開始・再開・入力解除と自己位置の開始条件を常設するカード。"""

    manual_start_requested = QtCore.pyqtSignal(bool)
    nearby_resume_requested = QtCore.pyqtSignal()
    numbered_start_requested = QtCore.pyqtSignal()
    task_a_exit_requested = QtCore.pyqtSignal()

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__('走行操作', parent)
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(self._build_manual_start_tab())
        self._start_button.setMinimumHeight(52)
        self._start_button.setProperty('primary', True)
        self._start_button.setStyleSheet('min-height: 38px;')

    # ---------- manual_start ----------
    def _build_manual_start_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        self._manual_start_value_label = QtWidgets.QLabel('-')
        self._manual_start_time_label = QtWidgets.QLabel('未送信')

        send_button = self._start_button = QtWidgets.QPushButton('自律走行を開始 / 再開')
        send_button.clicked.connect(lambda: self.manual_start_requested.emit(True))
        self._icp_check_label = QtWidgets.QLabel('自己位置推定はノード起動後から動作します。開始ボタンは走行だけを開始します。')
        self._icp_check_label.setWordWrap(True)
        self._icp_check_label.setMinimumHeight(44)
        self._icp_check_label.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Minimum)
        clear_button = self._clear_button = QtWidgets.QPushButton('開始入力を解除（走行停止ではない）')
        clear_button.setToolTip('開始入力の解除は車体の停止操作ではありません')
        clear_button.clicked.connect(lambda: self.manual_start_requested.emit(False))
        nearby_button = self._nearby_button = QtWidgets.QPushButton('近くの点から\n再開…')
        nearby_button.setToolTip('近くのウェイポイントから再開')
        nearby_button.clicked.connect(self.nearby_resume_requested.emit)
        numbered_button = self._numbered_button = QtWidgets.QPushButton('番号を指定して\n走行開始…')
        numbered_button.setMinimumHeight(42)
        numbered_button.clicked.connect(self.numbered_start_requested.emit)
        self._task_a_exit_button = QtWidgets.QPushButton('A失敗：出口から再開')
        self._task_a_exit_button.setMinimumHeight(42)
        self._task_a_exit_button.clicked.connect(self.task_a_exit_requested.emit)
        self._task_a_exit_button.setEnabled(False)
        self._task_a_exit_label = QtWidgets.QTextBrowser()
        self._task_a_exit_label.setFrameShape(QtWidgets.QFrame.NoFrame)
        self._task_a_exit_label.setFixedHeight(60)

        status_row = QtWidgets.QHBoxLayout()
        status_row.addWidget(QtWidgets.QLabel('現在値:'))
        status_row.addWidget(self._manual_start_value_label)
        status_row.addWidget(QtWidgets.QLabel('最終送信:'))
        status_row.addWidget(self._manual_start_time_label)
        status_row.addStretch(1)

        layout = QtWidgets.QVBoxLayout(widget)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(3)
        layout.addWidget(self._icp_check_label)
        layout.addWidget(send_button)
        selection_row = QtWidgets.QHBoxLayout()
        selection_row.addWidget(nearby_button)
        selection_row.addWidget(numbered_button)
        layout.addLayout(selection_row)
        layout.addWidget(self._task_a_exit_button)
        layout.addWidget(self._task_a_exit_label)
        layout.addStretch(1)
        layout.addLayout(status_row)
        layout.addWidget(clear_button)
        return widget

    def update_localization_check(self, snapshot):
        from robot_console.core.icp_readiness import icp_ready, requires_icp
        data = snapshot.icp_status
        active = requires_icp(snapshot.launch_profiles, data)
        if not active:
            self._start_button.setEnabled(True)
            self._icp_check_label.setText('自己位置推定はノード起動後から動作します。地図上の位置・向きを確認して開始してください。')
            self._icp_check_label.setStyleSheet('')
            return
        ready = icp_ready(data)
        labels = {'WAIT_INITIAL_POSE':'初期位置待ち', 'INITIALIZING':'初期照合中', 'RTK_TRACKING':'RTK優先測位中（ICP待機）', 'ICP_TRACKING':'ICP地図照合中', 'LIO_PREDICTION':'LIO予測中（ICP未確認）', 'NO_LIO':'LiDAR姿勢未受信'}
        label = labels.get(data.get('state'), '状態未受信') if data.get('connected') else '状態未受信・情報途絶'
        text = ('自己位置推定：'+label+'\n'+('位置確認可。地図上の位置・向きを確認後、開始してください。' if ready else '走行開始は未受付です。成立後に改めて開始してください。'))
        metrics = data.get('metrics', {})
        if isinstance(metrics, dict):
            overlap, median = metrics.get('overlap'), metrics.get('median_m')
            if all(isinstance(v,(int,float)) and math.isfinite(v) for v in (overlap, median)):
                text += f'\n一致率 {overlap*100:.1f}%　照合距離の中央値 {median:.3f} m（絶対位置精度ではありません）'
        loc = snapshot.localization_state
        if ready and all(v is not None and math.isfinite(v) for v in (loc.x_m,loc.y_m,loc.yaw_deg)):
            text += f'\n位置 X={loc.x_m:.2f} m　Y={loc.y_m:.2f} m　向き={loc.yaw_deg:.1f}°'
        if data.get('reason') and not ready:
            text += '\n'+str(data['reason'])
        self._icp_check_label.setText(text)
        self._icp_check_label.setStyleSheet('background:#e2f4e8;color:#174f2c;padding:8px;' if ready else 'background:#fff0cf;color:#624400;padding:8px;')
        self._start_button.setEnabled(ready)

    # ---------- Snapshot反映 ----------
    def update_task_a_recovery(self, snapshot) -> None:
        from robot_console.core.task_a_recovery import recovery_target, recovery_start_blocked
        status, request = snapshot.task_a_recovery, snapshot.task_a_resume
        enabled = bool(status.get('enabled'))
        self._task_a_exit_button.setVisible(enabled)
        self._task_a_exit_label.setVisible(enabled)
        blocked = recovery_start_blocked(snapshot)
        self._task_a_exit_button.setEnabled(recovery_target(snapshot) is not None
                                           and not snapshot.route_resume.get('pending') and not request.get('pending')
                                           and (not request.get('uncertain') or status.get('recovery_state') == 'unconfirmed'))
        text = ('ゲート出口などで停止し、本線の復帰点までの通路を確認。\n'
                '設定後は「自律走行を開始 / 再開」で発進します。')
        if request.get('message'):
            text = request['message'] + '\n' + text
        elif status.get('reason'):
            text = status['reason'] + '\n' + text
        if self._task_a_exit_label.toPlainText() != text:
            self._task_a_exit_label.setPlainText(text)
        if blocked:
            self._start_button.setEnabled(False)
        self._nearby_button.setEnabled(not blocked)
        self._numbered_button.setEnabled(not blocked)

    def update_snapshot(self, manual_controls: ManualControlsView) -> None:
        """`ManualControlsView` の内容を走行操作へ反映する。"""

        self._manual_start_value_label.setText(str(manual_controls.manual_start_value))
        self._manual_start_time_label.setText(
            _format_timestamp(manual_controls.manual_start_last_sent_at)
        )


class ManualInputCard(QtWidgets.QTabWidget):
    """信号・封鎖・障害物・静止画像の試験入力を切り替える。"""

    sig_recog_requested = QtCore.pyqtSignal(int)
    road_blocked_requested = QtCore.pyqtSignal(bool)
    obstacle_hint_override_requested = QtCore.pyqtSignal(bool, float, float, float)
    obstacle_hint_stop_requested = QtCore.pyqtSignal()
    frame_image_requested = QtCore.pyqtSignal(str)

    def __init__(self, parent: Optional[QtWidgets.QWidget] = None) -> None:
        super().__init__(parent)
        self.addTab(self._build_signal_tab(), TAB_TITLE_SIGNAL)
        self.addTab(self._build_road_blocked_tab(), TAB_TITLE_ROAD_BLOCKED)
        self.addTab(self._build_obstacle_hint_tab(), TAB_TITLE_OBSTACLE_HINT)
        self.addTab(self._build_frame_image_tab(), TAB_TITLE_FRAME_IMAGE)

    # ---------- signal ----------
    def _build_signal_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        self._sig_recog_value_label = QtWidgets.QLabel('-')
        self._sig_recog_time_label = QtWidgets.QLabel('未送信')

        self._sig_go_radio = QtWidgets.QRadioButton('GO')
        self._sig_stop_radio = QtWidgets.QRadioButton('STOP')
        self._sig_go_radio.setChecked(True)
        radio_group = QtWidgets.QButtonGroup(widget)
        radio_group.addButton(self._sig_go_radio)
        radio_group.addButton(self._sig_stop_radio)

        send_button = QtWidgets.QPushButton('sig_recog 送信')
        send_button.clicked.connect(self._on_sig_recog_send_clicked)

        status_row = QtWidgets.QHBoxLayout()
        status_row.addWidget(QtWidgets.QLabel('現在値:'))
        status_row.addWidget(self._sig_recog_value_label)
        status_row.addWidget(QtWidgets.QLabel('最終送信:'))
        status_row.addWidget(self._sig_recog_time_label)
        status_row.addStretch(1)

        radio_row = QtWidgets.QHBoxLayout()
        radio_row.addWidget(self._sig_go_radio)
        radio_row.addWidget(self._sig_stop_radio)
        radio_row.addStretch(1)

        layout = QtWidgets.QVBoxLayout(widget)
        layout.addLayout(status_row)
        layout.addLayout(radio_row)
        layout.addWidget(send_button)
        layout.addStretch(1)
        return widget

    def _on_sig_recog_send_clicked(self) -> None:
        value = SIG_RECOG_GO if self._sig_go_radio.isChecked() else SIG_RECOG_STOP
        self.sig_recog_requested.emit(value)

    # ---------- road_blocked ----------
    def _build_road_blocked_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        self._road_blocked_value_label = QtWidgets.QLabel('-')
        self._road_blocked_time_label = QtWidgets.QLabel('未送信')
        self._road_blocked_source_label = QtWidgets.QLabel('-')

        self._road_blocked_true_radio = QtWidgets.QRadioButton('True（封鎖）')
        self._road_blocked_false_radio = QtWidgets.QRadioButton('False（解除）')
        self._road_blocked_false_radio.setChecked(True)
        radio_group = QtWidgets.QButtonGroup(widget)
        radio_group.addButton(self._road_blocked_true_radio)
        radio_group.addButton(self._road_blocked_false_radio)

        send_button = QtWidgets.QPushButton('road_blocked 送信')
        send_button.clicked.connect(self._on_road_blocked_send_clicked)

        status_row = QtWidgets.QHBoxLayout()
        status_row.addWidget(QtWidgets.QLabel('現在値:'))
        status_row.addWidget(self._road_blocked_value_label)
        status_row.addWidget(QtWidgets.QLabel('入力元:'))
        status_row.addWidget(self._road_blocked_source_label)
        status_row.addWidget(QtWidgets.QLabel('最終送信:'))
        status_row.addWidget(self._road_blocked_time_label)
        status_row.addStretch(1)

        radio_row = QtWidgets.QHBoxLayout()
        radio_row.addWidget(self._road_blocked_true_radio)
        radio_row.addWidget(self._road_blocked_false_radio)
        radio_row.addStretch(1)

        layout = QtWidgets.QVBoxLayout(widget)
        layout.addLayout(status_row)
        layout.addLayout(radio_row)
        layout.addWidget(send_button)
        layout.addStretch(1)
        return widget

    def _on_road_blocked_send_clicked(self) -> None:
        value = self._road_blocked_true_radio.isChecked()
        if value:
            confirmed = QtWidgets.QMessageBox.question(
                self,
                'road_blocked 送信確認',
                'road_blocked = True を送信します。よろしいですか。',
            )
            if confirmed != QtWidgets.QMessageBox.Yes:
                return
        self.road_blocked_requested.emit(value)

    # ---------- obstacle_hint ----------
    def _build_obstacle_hint_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()

        self._obstacle_clearance_spin = QtWidgets.QDoubleSpinBox()
        self._obstacle_clearance_spin.setRange(0.0, 100.0)
        self._obstacle_clearance_spin.setSuffix(' m')
        self._obstacle_left_spin = QtWidgets.QDoubleSpinBox()
        self._obstacle_left_spin.setRange(-10.0, 10.0)
        self._obstacle_left_spin.setSuffix(' m')
        self._obstacle_right_spin = QtWidgets.QDoubleSpinBox()
        self._obstacle_right_spin.setRange(-10.0, 10.0)
        self._obstacle_right_spin.setSuffix(' m')

        spin_row = QtWidgets.QHBoxLayout()
        spin_row.addWidget(QtWidgets.QLabel('前方余裕:'))
        spin_row.addWidget(self._obstacle_clearance_spin)
        spin_row.addWidget(QtWidgets.QLabel('左オフセット:'))
        spin_row.addWidget(self._obstacle_left_spin)
        spin_row.addWidget(QtWidgets.QLabel('右オフセット:'))
        spin_row.addWidget(self._obstacle_right_spin)
        spin_row.addStretch(1)

        self._obstacle_front_blocked_check = QtWidgets.QCheckBox('front_blocked')
        start_button = QtWidgets.QPushButton('固定送出 開始')
        start_button.clicked.connect(self._on_obstacle_hint_start_clicked)
        stop_button = QtWidgets.QPushButton('固定送出 停止')
        stop_button.clicked.connect(self._on_obstacle_hint_stop_clicked)

        control_row = QtWidgets.QHBoxLayout()
        control_row.addWidget(self._obstacle_front_blocked_check)
        control_row.addWidget(start_button)
        control_row.addWidget(stop_button)
        control_row.addStretch(1)

        self._obstacle_override_state_label = QtWidgets.QLabel('送出中: いいえ')
        self._obstacle_time_label = QtWidgets.QLabel('未送信')
        status_row = QtWidgets.QHBoxLayout()
        status_row.addWidget(self._obstacle_override_state_label)
        status_row.addWidget(QtWidgets.QLabel('最終送信:'))
        status_row.addWidget(self._obstacle_time_label)
        status_row.addStretch(1)

        layout = QtWidgets.QVBoxLayout(widget)
        layout.addLayout(spin_row)
        layout.addLayout(control_row)
        layout.addLayout(status_row)
        layout.addStretch(1)
        return widget

    def _on_obstacle_hint_start_clicked(self) -> None:
        confirmed = QtWidgets.QMessageBox.question(
            self,
            'obstacle_hint 固定送出確認',
            'obstacle_avoidance_hint の固定送出を開始します。よろしいですか。',
        )
        if confirmed != QtWidgets.QMessageBox.Yes:
            return
        self.obstacle_hint_override_requested.emit(
            self._obstacle_front_blocked_check.isChecked(),
            self._obstacle_clearance_spin.value(),
            self._obstacle_left_spin.value(),
            self._obstacle_right_spin.value(),
        )

    def _on_obstacle_hint_stop_clicked(self) -> None:
        confirmed = QtWidgets.QMessageBox.question(
            self,
            'obstacle_hint 固定送出停止確認',
            'obstacle_avoidance_hint の固定送出を停止します。よろしいですか。',
        )
        if confirmed != QtWidgets.QMessageBox.Yes:
            return
        self.obstacle_hint_stop_requested.emit()

    # ---------- frame_image ----------
    def _build_frame_image_tab(self) -> QtWidgets.QWidget:
        widget = QtWidgets.QWidget()
        self._frame_image_path_edit = QtWidgets.QLineEdit()
        self._frame_image_path_edit.setPlaceholderText('静止画ファイルパス')
        browse_button = QtWidgets.QPushButton('参照')
        browse_button.clicked.connect(self._on_frame_image_browse_clicked)
        send_button = QtWidgets.QPushButton('frame_image_path 送信')
        send_button.clicked.connect(self._on_frame_image_send_clicked)

        path_row = QtWidgets.QHBoxLayout()
        path_row.addWidget(self._frame_image_path_edit)
        path_row.addWidget(browse_button)

        layout = QtWidgets.QVBoxLayout(widget)
        layout.addLayout(path_row)
        layout.addWidget(send_button)
        layout.addStretch(1)
        return widget

    def _on_frame_image_browse_clicked(self) -> None:
        path, _filter = QtWidgets.QFileDialog.getOpenFileName(self, '静止画ファイルを選択')
        if path:
            self._frame_image_path_edit.setText(path)

    def _on_frame_image_send_clicked(self) -> None:
        path = self._frame_image_path_edit.text().strip()
        if path:
            self.frame_image_requested.emit(path)

    def update_snapshot(self, manual_controls: ManualControlsView) -> None:
        """試験入力の現在値と送信時刻を更新する。"""

        sig_text = {SIG_RECOG_GO: 'GO', SIG_RECOG_STOP: 'STOP'}.get(
            manual_controls.sig_recog_value, '-'
        )
        self._sig_recog_value_label.setText(sig_text)
        self._sig_recog_time_label.setText(
            _format_timestamp(manual_controls.sig_recog_last_sent_at)
        )

        self._road_blocked_value_label.setText(str(manual_controls.road_blocked_value))
        self._road_blocked_source_label.setText(manual_controls.road_blocked_source)
        self._road_blocked_time_label.setText(
            _format_timestamp(manual_controls.road_blocked_last_sent_at)
        )

        override_text = 'はい' if manual_controls.obstacle_hint_override_active else 'いいえ'
        self._obstacle_override_state_label.setText(f'送出中: {override_text}')
        self._obstacle_time_label.setText(
            _format_timestamp(manual_controls.obstacle_hint_last_sent_at)
        )
