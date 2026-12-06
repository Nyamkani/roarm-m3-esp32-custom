"""Manual control display and explicit, default-No approval dialog."""
import json
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QCheckBox, QFormLayout, QGroupBox, QLabel, QScrollArea, QWidget,
                               QMessageBox, QPlainTextEdit, QPushButton, QVBoxLayout)
from app.manual_control import ACTIONS, FRESH_SECONDS, ManualController


class ManualPanel(QGroupBox):
    action_requested = Signal(str)
    approved = Signal(bool)
    reconcile_requested = Signal()

    def __init__(self) -> None:
        super().__init__("Phase 2 Manual Control")
        self.dialog: QMessageBox | None = None
        outer = QVBoxLayout(self)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        scroll.setWidget(content)
        outer.addWidget(scroll)
        layout = QVBoxLayout(content)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.request_notice = QLabel("수동 요청 미접수")
        self.request_notice.setWordWrap(True)
        layout.addWidget(self.request_notice)
        status_form = QFormLayout()
        status_form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.status_labels = {}
        for key in ("Motor FSM", "Operation", "Torque OFF Verified", "Feedback Valid", "Last T211", "Parking history", "Application readiness"):
            value = QLabel("—")
            value.setWordWrap(True)
            self.status_labels[key] = value
            status_form.addRow(key, value)
        layout.addLayout(status_form)
        self.monitor = QCheckBox("Auto T211 — 읽기 전용 상태 유지")
        layout.addWidget(self.monitor)
        hint = QLabel("실행 중 T211 500 ms / idle Auto 최소 1000 ms. 캐시 Freshness 2000 ms와 별개입니다. 2000 ms 초과 시 STALE. "
                      "UNKNOWN 잠금은 Refresh / Reconcile로 확인합니다.")
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.reconcile_button = QPushButton("Refresh / Reconcile Status (T211 only)")
        self.reconcile_button.clicked.connect(self.reconcile_requested.emit)
        layout.addWidget(self.reconcile_button)
        self.buttons: dict[str, QPushButton] = {}
        form = QFormLayout()
        form.setRowWrapPolicy(QFormLayout.RowWrapPolicy.WrapLongRows)
        self.conditions: dict[str, QLabel] = {}
        for name, action in ACTIONS.items():
            button = QPushButton(action.label)
            button.clicked.connect(lambda checked=False, n=name: self.action_requested.emit(n))
            self.buttons[name] = button
            condition = " / ".join(action.states) + " + fresh T211 + 승인"
            if name == "full":
                condition += " + 이번 연결 Parking 성공 이력"
            label = QLabel(condition)
            label.setWordWrap(True)
            self.conditions[name] = label
            form.addRow(button, label)
        layout.addLayout(form)
        warning = QLabel("No Park OFF: 중력 낙하 위험 — 기계적 지지 필수.\n"
                         "Timeout/연결 종료는 정지나 토크 OFF가 아닙니다. 자동 OFF/Recovery 없음.")
        warning.setWordWrap(True)
        layout.addWidget(warning)
        self.progress = QLabel()
        self.progress.setWordWrap(True)
        layout.addWidget(self.progress)
        self.home = QPlainTextEdit()
        self.home.setReadOnly(True)
        self.home.setMaximumHeight(150)
        layout.addWidget(self.home)

    def refresh(self, control: ManualController, now: float) -> None:
        status = control.status
        self.monitor.setEnabled(control.connected)
        age = "미수신" if control.status_at is None else f"{max(0, now-control.status_at)*1000:.0f} ms"

        self.summary.setText(
            f"Connection: {'Connected' if control.connected else 'Disconnected'} | "
            f"{'FRESH' if control.fresh(now) else 'STALE/UNKNOWN'} | age={age} | 기준={FRESH_SECONDS*1000:.0f} ms\n"
            f"Auto T211: {'ON' if self.monitor.isChecked() else 'OFF'} (OFF에서도 수동 T211 갱신 가능)"
            + (" / Auto T211 PAUSED; Auto T221 low priority after ACK" if control.active else ""))
        values = (status.get('state', 'UNKNOWN'),
                  f"{status.get('operation', 'UNKNOWN')} / {status.get('operation_status', 'UNKNOWN')}",
                  status.get('torque_off_verified', 'UNKNOWN'), status.get('feedback_valid', 'UNKNOWN'),
                  control.status_stamp, f"{control.park_verified} (물리 위치 보증 아님)",
                  f"{status.get('application_ready', 'UNKNOWN')} / {status.get('application_ready_reason', 'UNKNOWN')} "
                  f"/ Calibration bypass={status.get('calibration_bypass_active', 'UNKNOWN')} "
                  "(개발용 우회는 정식 보정 아님; 수동 명령 허가와 별도)")
        for label, value in zip(self.status_labels.values(), values):
            label.setText(str(value))
        for name, button in self.buttons.items():
            reason = control.allowed(name, now)
            allowed = reason is None
            block = ("다른 작업 진행 중" if control.active else
                     "T211 재동기화 진행 중" if control.sync_phase != "IDLE" else reason)
            self.conditions[name].setText(block or "실행 가능: 승인 전후 T211 재검사 필요")
            button.setToolTip(block or ACTIONS[name].warning)
            button.setEnabled(control.connected and not control.active and control.sync_phase == "IDLE" and allowed)
        self.reconcile_button.setEnabled(control.connected and not control.active and control.sync_phase == "IDLE")
        elapsed = max(0, (control.ended if control.ended is not None else now) - control.started) if control.name or control.last_name else 0
        display_phase = {"PREFLIGHT": "PRECHECK (현재 UART 완료 대기)",
                         "WAIT_PREFLIGHT": "PRECHECK (새 T211 응답 대기)", "CONFIRM": "WAITING_APPROVAL",
                         "RECHECK": "VERIFYING_STATE", "WAIT_RECHECK": "VERIFYING_STATE",
                         "READY": "SENDING (전송 예약)", "ACK": "SENDING / ACK 대기",
                         "RUNNING": "RUNNING (ACK_ACCEPTED)", "DONE": control.result}.get(control.phase, control.phase)
        self.progress.setText(f"Action: {control.name or control.last_name or '—'} | Phase: {display_phase}\n"
                              f"Start: {control.started_stamp} | Elapsed: {elapsed:.1f}s\n"
                              f"Result: {control.result}\n{control.message}\n{control.sync_message}")
        self.home.setPlainText("HOME T229\n" + json.dumps(control.home, ensure_ascii=False, indent=2))
        if control.phase != "CONFIRM" and self.dialog is not None:
            self.dialog.reject()

    def confirm(self, name: str) -> None:
        if self.dialog is not None:
            return
        action = ACTIONS[name]
        dialog = QMessageBox(QMessageBox.Icon.Warning, action.label + " — 명시적 승인",
                             action.warning + "\n\n승인 후 T211을 다시 확인합니다. 실행을 승인하시겠습니까?",
                             QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, self)
        dialog.setDefaultButton(QMessageBox.StandardButton.No)
        dialog.setEscapeButton(QMessageBox.StandardButton.No)
        self.dialog = dialog
        dialog.finished.connect(self._confirmed)
        dialog.open()  # No nested exec loop; polling/timeout/disconnect continue normally.

    def _confirmed(self, result: int) -> None:
        dialog, self.dialog = self.dialog, None
        self.approved.emit(result == QMessageBox.StandardButton.Yes)
        if dialog is not None:
            dialog.deleteLater()
