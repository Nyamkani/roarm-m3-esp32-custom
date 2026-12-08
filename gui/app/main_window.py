"""GUI orchestration; serial operations belong exclusively to SerialWorker."""
import time
import json
from copy import deepcopy
from app.diagnostics import Diagnostics, stamp
from app.fault_monitor import FaultMonitor
from app.widgets.fault_panel import FaultPanel
from app.widgets.safety_panel import SafetyPanel
from app.widgets.tracking_panel import TrackingPanel
from typing import Any
from PySide6.QtCore import QTimer, Qt, Slot
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import QLabel, QMessageBox, QMainWindow, QScrollArea, QSplitter, QTabWidget, QVBoxLayout, QWidget
from app.protocol import encode_command
from app.serial_worker import PortScanner, SerialWorker
from app.widgets.command_panel import CommandPanel
from app.widgets.connection_panel import ConnectionPanel
from app.widgets.log_panel import LogPanel
from app.widgets.servo_panel import ServoPanel
from app.widgets.register_panel import RegisterPanel
from app.widgets.status_panel import StatusPanel
from app.widgets.pose_view import PoseView
from app.manual_control import ApprovedAction, ManualController
from app.widgets.manual_panel import ManualPanel
from app.position_move import PositionController, PositionRequest
from app.protocol import is_read_query
from app.widgets.position_panel import PositionPanel


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("RoArm-M3 — Diagnostics / Phase 2 Manual Control")
        self.resize(1280, 950)
        self.worker: SerialWorker | None = None
        self.scanner: PortScanner | None = None
        self.connected = False
        self.busy = False
        self.closing = False
        self.next_poll = {211: 0.0, 221: 0.0}
        self.control = ManualController()
        self.position = PositionController()
        self.diagnostics = Diagnostics()
        self.faults = FaultMonitor()
        self.send_not_before = 0.0
        self.raw_confirmation = None
        self.control_log_state = None
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        self.connection = ConnectionPanel()
        self.command = CommandPanel()
        self.status = StatusPanel()
        self.manual = ManualPanel()
        self.position_panel = PositionPanel()
        self.position_panel.requested.connect(self.start_position)
        self.position_panel.approved.connect(lambda yes: self.position.confirm(yes, time.monotonic()))
        self.safety = SafetyPanel()
        self.manual.layout().insertWidget(0, self.safety)
        self.fault_panel = FaultPanel()
        self.servo = ServoPanel()
        self.registers = RegisterPanel()
        self.servo.layout().addWidget(self.registers)
        self.registers.read_requested.connect(self.start_register_read)
        self.registers.read_all_requested.connect(lambda: self.start_register_read(0))
        self.registers.refresh_requested.connect(self.reconcile_status)
        self.pose = PoseView()
        self.tracking = TrackingPanel()
        self.tracking.export_finished.connect(lambda: self.close() if self.closing else None)
        self.log = LogPanel()
        layout.addWidget(self.connection)
        layout.addWidget(self.command)
        self.fault_banner = QLabel()
        self.fault_banner.setWordWrap(True)
        self.fault_banner.setStyleSheet('background:#a81818;color:white;font-weight:bold;padding:6px;')
        self.fault_banner.setVisible(False)
        layout.addWidget(self.fault_banner)
        split = QSplitter(Qt.Orientation.Horizontal)
        self.control_tabs = QTabWidget()
        self.control_tabs.addTab(self.status, "Status")
        self.control_tabs.addTab(self.manual, "Manual Control")
        self.position_scroll = QScrollArea()
        self.position_scroll.setWidgetResizable(True)
        self.position_scroll.setWidget(self.position_panel)
        self.control_tabs.addTab(self.position_scroll, "Position Move")
        self.control_tabs.addTab(self.fault_panel, "Error / Fault")
        split.addWidget(self.control_tabs)
        right = QWidget()
        right_layout = QVBoxLayout(right)
        self.feedback_tabs = QTabWidget()
        self.feedback_tabs.addTab(self.servo, "Servo Feedback")
        self.feedback_tabs.addTab(self.pose, "Pose View")
        self.tracking_scroll = QScrollArea()
        self.tracking_scroll.setWidgetResizable(True)
        self.tracking_scroll.setWidget(self.tracking)
        self.feedback_tabs.addTab(self.tracking_scroll, "Position Tracking")
        feedback_split = QSplitter(Qt.Orientation.Vertical)
        feedback_split.addWidget(self.feedback_tabs)
        feedback_split.addWidget(self.log)
        feedback_split.setSizes([600, 150])
        right_layout.addWidget(feedback_split)
        split.addWidget(right)
        split.setSizes([450, 830])
        layout.addWidget(split, 1)
        self.command.ready(False)
        self.command.poll211.setEnabled(False)
        self.command.poll221.setEnabled(False)
        self.connection.refresh.clicked.connect(self.refresh_ports)
        self.connection.connect_button.clicked.connect(self.connect_port)
        self.connection.disconnect_button.clicked.connect(self.disconnect_port)
        self.command.send.connect(self.send_raw_command)
        self.manual.action_requested.connect(self.start_action)
        self.manual.approved.connect(self.confirm_action)
        self.manual.reconcile_requested.connect(self.reconcile_status)
        # One checkbox state and one scheduler; no second polling transport.
        self.manual.monitor.toggled.connect(self.command.poll211.setChecked)
        self.command.poll211.toggled.connect(self.manual.monitor.setChecked)
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.tick)
        self.timer.start()
        self.refresh_ports()

    @Slot()
    def refresh_ports(self) -> None:
        if self.scanner is not None:
            return
        self.scanner = PortScanner()
        self.connection.refresh.setEnabled(False)
        self.scanner.ports.connect(self.connection.set_ports)
        self.scanner.error.connect(lambda text: self.log.append("ERROR", text))
        self.scanner.finished.connect(self.scan_finished)
        self.scanner.start()

    @Slot()
    def scan_finished(self) -> None:
        if self.scanner is not None:
            self.scanner.deleteLater()
            self.scanner = None
        self.connection.refresh.setEnabled(True)
        if self.closing:
            self.close()

    @Slot()
    def connect_port(self) -> None:
        if self.worker is not None or self.closing:
            return
        port = self.connection.port.currentData()
        if not port:
            self.log.append("ERROR", "시리얼 포트를 선택하세요")
            return
        self.command.stop_polling()
        self.status.reset("연결 대기")
        self.servo.invalidate("연결 대기")
        self.pose.invalidate("연결 대기")
        self.connection.set_active(True)
        self.connection.status.setText("Connecting…")
        self.worker = SerialWorker(port, self.connection.baud.value(), self.command.timeout.value() / 1000)
        self.worker.connection.connect(self.connection_changed)
        self.worker.event.connect(self.handle_log)
        self.worker.response_timed.connect(self.handle_response)
        self.worker.action_ack.connect(self.handle_ack)
        self.worker.position_ack.connect(self.handle_position_ack)
        self.worker.action_written.connect(self.handle_action_written)
        self.worker.failure.connect(self.handle_failure)
        self.worker.result.connect(self.command.result.setText)
        self.worker.idle.connect(self.request_finished)
        self.worker.finished.connect(self.worker_finished)
        self.worker.start()

    @Slot()
    def disconnect_port(self) -> None:
        if self.raw_confirmation is not None:
            self.raw_confirmation.reject()
        self.registers.model.stop("연결이 끊어져 이전 결과를 보존했습니다.")
        self.control.connection(False, time.monotonic())
        self.position.connection(False)
        self.faults.connection(False)
        self.stop_diagnostics()
        self.command.stop_polling()
        self.connected = False
        self.tracking.connection(False)
        self.command.ready(False)
        self.pose.invalidate("DISCONNECTED")
        self.refresh_control_status(time.monotonic())
        if self.worker is not None:
            self.connection.status.setText("Disconnecting…")
            self.worker.stop()

    @Slot(bool, str)
    def connection_changed(self, connected: bool, message: str) -> None:
        self.connected = connected and not self.closing
        self.tracking.connection(self.connected)
        self.control.connection(self.connected, time.monotonic())
        self.position.connection(self.connected)
        self.faults.connection(self.connected)
        self.busy = False
        self.command.stop_polling()
        self.command.ready(self.connected)
        for checkbox in (self.command.poll211, self.command.poll221):
            checkbox.setEnabled(self.connected)
        self.connection.status.setText(message)
        self.log.append("CONNECTION", message)
        if not self.connected:
            if self.raw_confirmation is not None:
                self.raw_confirmation.reject()
            self.registers.model.stop("연결이 끊어져 이전 결과를 보존했습니다.")
            self.stop_diagnostics()
            self.status.reset("연결 해제")
            self.servo.invalidate("DISCONNECTED")
            self.pose.invalidate("DISCONNECTED")
        self.registers.refresh(self.control, time.monotonic())

    @Slot()
    def worker_finished(self) -> None:
        if self.worker is not None:
            self.worker.deleteLater()
            self.worker = None
        self.connection.set_active(False)
        if self.closing:
            self.close()

    def raw_block_reason(self) -> str | None:
        if not self.connected or self.worker is None:
            return '연결되지 않았습니다'
        if self.busy:
            return 'UART 응답 대기 중'
        if self.control.active or self.control.sync_phase != 'IDLE':
            return 'Manual Control 작업/동기화 중'
        if self.position.execution or self.position.phase != 'IDLE':
            return 'POSITION 작업 진행 중'
        if self.registers.model.active:
            return 'Register Diagnostics 진행 중'
        return None  # UNKNOWN telemetry is not ownership of a RAW operation.

    @Slot(str)
    def send_raw_command(self, text: str) -> None:
        """Raw console bypasses GUI command allowlists, not firmware constraints."""
        try:
            command, wire = encode_command(text, allow_write=True)
            read_only = is_read_query(text)
            if read_only:
                self.send_command(text)
                return
            if self.raw_confirmation is not None:
                raise ValueError("다른 RAW 명령 확인 중")
            if self.raw_block_reason():
                raise ValueError(self.raw_block_reason())
            box = QMessageBox(QMessageBox.Icon.Warning, "RAW 쓰기 명령",
                f"T{command} 쓰기 명령을 전송합니다. GUI는 목표/토크 안전을 검증하지 않습니다.\n"
                "펌웨어가 최종 허가하며, ACK는 완료가 아닙니다. 진행하시겠습니까?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No, self)
            box.setDefaultButton(QMessageBox.StandardButton.No)
            self.raw_confirmation = box
            def done(result: int) -> None:
                self.raw_confirmation = None
                if result == QMessageBox.StandardButton.Yes:
                    if self.send_command(text, raw_write=True):
                        self.control.status_at = None
                        self.control.park_verified = False
                        self.position.fail('RAW 쓰기 후 상태 불확실 — Position Refresh 필요')
                        self.position.cache.clear()
                box.deleteLater()
            box.finished.connect(done)
            box.open()
        except ValueError as exc:
            self.command.result.setText('RAW 전송 차단: ' + str(exc))
            self.log.append("ERROR", str(exc))

    @Slot(str)
    def send_command(self, text: str, internal: bool = False, best_effort: bool = False,
                     raw_write: bool = False) -> bool:
        try:
            command, wire = encode_command(text, register_access=internal or is_read_query(text), allow_write=raw_write)
            if not self.connected or self.worker is None:
                raise ValueError("연결되지 않았습니다")
            if self.busy:
                raise ValueError("이전 조회 응답 대기 중; 추가 전송 차단")
            if command == 232 and not internal and self.tracking.capture.mode != 'IDLE':
                raise ValueError('Position Tracking 조회 작업 진행 중; 중지 후 수동 T232 사용')
            if command == 232 and time.monotonic() < self.tracking.capture.next_due:
                raise ValueError('T232 최소 간격 500 ms')
            if not internal and (self.control.active or self.position.phase != "IDLE"):
                raise ValueError("제어 작업 승인/ACK 확인 중; 조회는 스케줄러가 수행합니다")
            if time.monotonic() < self.send_not_before:
                raise ValueError("요청 최소 간격 200 ms; 잠시 후 조회하세요")
            canonical = wire.decode().strip()
            if raw_write and self.raw_block_reason():
                raise ValueError(self.raw_block_reason())
            submitted = self.worker.submit_raw(canonical) if raw_write else self.worker.submit(canonical)
            if not submitted:
                raise ValueError("통신 Worker가 요청을 받을 수 없습니다")
            self.busy = True
            if command == 232:
                self.tracking.capture.next_due = time.monotonic() + .5
            self.send_not_before = time.monotonic() + 0.2
            self.command.ready(False)
            self.command.remember(canonical)
            self.command.result.setText(f"T{command} 전송 대기")
            self.next_poll[command] = time.monotonic() + self.command.period.currentData() / 1000
            return True
        except ValueError as exc:
            self.faults.record("REQUEST_SKIPPED" if best_effort else "COMMAND_REJECTED", str(exc))
            self.log.append("ERROR", str(exc))
            self.command.result.setText(f"전송 실패/차단: {exc}")
            if internal and self.control.active and not best_effort:
                self.control.finish("UNKNOWN", f"Status submission failed: {exc}", time.monotonic())
                self.disconnect_port()
            return False

    @Slot()
    def request_finished(self) -> None:
        self.busy = False
        self.command.ready(self.connected)
        self.refresh_control_status(time.monotonic())

    @Slot(object, float)
    def handle_response(self, data: dict[str, Any], received_at: float | None = None) -> None:
        if not self.connected:
            return
        self.control.response(data, time.monotonic() if received_at is None else received_at)
        self.registers.model.response(data, self.control, time.monotonic() if received_at is None else received_at)
        self.position.response(data, self.control, time.monotonic() if received_at is None else received_at)
        if data["T"] not in (233,240,241):
            self.status.update_response(data)
        new_fault = self.faults.response(data)
        if self.diagnostics.response(data):
            self.log.append("HOME_DIAGNOSTIC", json.dumps(self.diagnostics.report, ensure_ascii=False))
            if self.diagnostics.report.get('collection', '').startswith('COLLECTED'):
                self.faults.record('FAULT_DIAGNOSTIC', self.diagnostics.report)
        self.refresh_control_status(time.monotonic())
        if new_fault and self.diagnostics.report.get('collection') != 'PENDING':
            self.diagnostics.capture(self.control, time.monotonic(), 'FSM fault / operation failure observed')
            self.log.append('FAULT_DIAGNOSTIC', json.dumps(self.diagnostics.report, ensure_ascii=False))
        if data["T"] == 221:
            self.servo.update_response(data)
            self.pose.update_response(data)
            if data.get("ok") is True and self.pose.canvas.pose is not None:
                self.diagnostics.snapshot = {'received_at': self.pose.last_update,
                                             'monotonic': self.pose.received_at, 'data': deepcopy(data)}
                self.faults.snapshot = deepcopy(self.diagnostics.snapshot)
        elif data['T'] == 232:
            self.tracking.response(data)

    def stop_diagnostics(self) -> None:
        incomplete = self.diagnostics.report.get('collection') == 'PENDING'
        self.diagnostics.disconnect()
        if incomplete:
            self.log.append("HOME_DIAGNOSTIC", json.dumps(self.diagnostics.report, ensure_ascii=False))

    @Slot(str, str)
    def handle_log(self, kind: str, text: str) -> None:
        self.log.append(kind, text)
        if kind == "ESP-IDF" and any(marker in text for marker in ("rst:0x", "ESP-ROM:", "boot: ESP-IDF")):
            self.registers.model.stop("재부팅 의심 — 이전 결과 보존, T211 재확인 필요")
            self.control.status_at = None
            self.position.fail("재부팅 의심 — 펌웨어 재조회 필요")
            self.position.cache.clear()
            self.position.feedback = None
        self.diagnostics.log(kind, text)
        self.faults.log(kind, text)

    def refresh_control_status(self, now: float) -> None:
        if self.diagnostics.observe(self.control, now):
            self.log.append("HOME_DIAGNOSTIC", json.dumps(self.diagnostics.report, ensure_ascii=False))
        s = self.control.status
        self.pose.fsm_text = f"FSM: {s.get('state', 'UNKNOWN')} / {s.get('operation', 'UNKNOWN')} / {s.get('home_phase', 'UNKNOWN')} / stage={self.control.home.get('home_stage', 'UNKNOWN')} (last T229) / T211 {'FRESH' if self.control.fresh(now) else 'STALE'}; ERROR phase may be historical"
        self.registers.refresh(self.control, now)
        self.manual.refresh(self.control, now)
        self.position_panel.refresh(self.position, self.control, now)
        if self.position.reserved:
            for button in self.manual.buttons.values():
                button.setEnabled(False)
                button.setToolTip('POSITION 작업/UNKNOWN 재동기화 필요')
        if self.position.execution or self.position.phase != 'IDLE':
            self.manual.reconcile_button.setEnabled(False)
        self.faults.terminal(self.control)
        self.safety.refresh(self.control, now)
        self.fault_panel.refresh(self.faults, self.control, self.diagnostics.report, now)
        fault = self.control.status.get('state') in ('ERROR', 'FAULT_HOLD')
        failed = self.control.status.get('operation_status') == 'FAILED'
        self.fault_banner.setVisible(fault or failed)
        self.fault_banner.setText(f"FAULT: {self.control.status.get('state')} / {self.control.status.get('operation')} / {self.control.status.get('operation_status')} — Error / Fault 탭 확인. 정지/토크 OFF 보장 없음")
        state = "FRESH" if self.control.fresh(now) else "STALE/UNKNOWN"
        self.status.freshness.setText(f"T211: {state} | {self.control.status_stamp}")

    @Slot()
    def tick(self) -> None:
        self.servo.refresh_age()
        self.pose.refresh_age()
        now = time.monotonic()
        if self.registers.model.active and now >= self.registers.model.deadline:
            self.registers.model.stop("조회 시간 초과 — 이전 결과 보존, 자동 재시도 없음")
        self.control.check_timeout(now)  # Operation timeout does not close a healthy UART.
        self.tracking.pause.setText('T232 신규 조회 일시 정지: Manual Control / 상태 동기화 우선'
            if (self.control.active and self.control.phase != 'RUNNING') or self.control.sync_phase != 'IDLE' else
            '우선순위: 제어 → FSM/상태 T211/T221 → T233 → T232')
        # An outstanding UART read/ACK still owns busy until Worker idle/failure.
        # Never clear transport ownership just because an operation ended.
        self.refresh_control_status(now)
        log_state = (self.control.phase, self.control.result, self.control.message)
        if log_state != self.control_log_state:
            self.log.append("CONTROL", " / ".join(log_state))
            self.control_log_state = log_state
        if self.position.phase == 'CONFIRM':
            self.position_panel.confirm(self.position)
        if self.control.phase == "CONFIRM":
            self.manual.confirm(self.control.name)
        if not self.connected or self.busy or self.raw_confirmation is not None:
            return
        if now < self.send_not_before:
            return
        if not self.control.active and self.control.sync_phase == 'IDLE' and self.schedule_position(now):
            return
        request = self.control.request(now)
        if isinstance(request, ApprovedAction):
            if self.worker is None or not self.worker.submit_action(request):
                self.control.finish("UNKNOWN", "Action submission failed", now)
                self.disconnect_port()
            else:
                self.busy = True
                self.send_not_before = now + 0.2
                self.command.ready(False)
            return
        if isinstance(request, int):
            self.send_command('{"T":%d}' % request, internal=True)
            return
        if self.control.active:
            # Only after ACK; operation status reads above always win. Best-effort
            # T221 has no queue, no catch-up, and at least 500 ms between attempts.
            if self.control.phase == "RUNNING" and self.command.poll221.isChecked() and now >= self.next_poll[221]:
                self.send_command('{"T":221}', internal=True, best_effort=True)
                self.next_poll[221] = now + max(.5, self.command.period.currentData()/1000)
                return
            if self.control.phase == 'RUNNING':
                self.schedule_tracking(now)
            return
        if self.control.sync_phase != "IDLE":
            return
        diagnostic = self.diagnostics.request()
        if diagnostic is not None:
            if not self.send_command('{"T":%d}' % diagnostic, internal=True):
                self.diagnostics.pending.clear()
                self.diagnostics.waiting = None
                self.diagnostics.report['collection'] = 'INCOMPLETE: read submission failed; no retry'
                self.log.append("HOME_DIAGNOSTIC", json.dumps(self.diagnostics.report, ensure_ascii=False))
            return
        enabled = [command for command, box in ((211, self.command.poll211), (221, self.command.poll221)) if box.isChecked()]
        # Fixed priority among due polls, no backlog: one future deadline per T.
        for command in enabled:  # T211 before T221
            if now >= self.next_poll[command]:
                self.send_command('{"T":%d}' % command)
                self.next_poll[command] = now + max(1.0, self.command.period.currentData()/1000)
                return
        if self.schedule_registers(now):
            return
        self.schedule_tracking(now)

    def schedule_registers(self, now: float) -> bool:
        request = self.registers.model.request(self.control, now)
        if request is not None:
            if not self.send_command(json.dumps(request), internal=True, best_effort=True):
                self.registers.model.stop("요청 등록 실패 — 자동 재시도 없음")
            return True
        return self.registers.model.active

    @Slot(int)
    def start_register_read(self, servo_id: int) -> None:
        try:
            if self.raw_confirmation is not None:
                raise ValueError("RAW 승인 대기 중")
            if self.position.reserved:
                raise ValueError('POSITION 작업/UNKNOWN 중 Register Read 차단')
            if servo_id == 0:
                self.registers.model.start_all(self.control, time.monotonic())
            else:
                self.registers.model.start(servo_id, self.control, time.monotonic())
        except ValueError as exc:
            self.registers.model.message = str(exc)
        self.registers.refresh(self.control, time.monotonic())

    def schedule_tracking(self, now: float) -> None:
        # Lowest-priority diagnostics, no independent transport/backlog. Only
        # idle or ACK-accepted RUNNING reaches here, never approval/ACK waiting.
        if self.tracking.capture.mode in ('DISCOVER', 'DUMP') and (
                self.control.active or self.control.status.get('state') in ('HOMING', 'PARKING', 'DISARMING')):
            self.tracking.pause.setText('전체 다운로드 대기 — HOME/PARK 종료 후 조회 (제어/상태 우선)')
            return
        tracking_request = self.tracking.request(now)
        if tracking_request is not None:
            if self.send_command(json.dumps(tracking_request), internal=True, best_effort=True):
                self.tracking.capture.sent(tracking_request['seq'], now)
                self.tracking.refresh()
            else:
                self.tracking.capture.stop('T232 요청 등록 실패 — 자동 재시도 없음')
                self.tracking.refresh()

    def request_notice(self, message: str) -> None:
        self.manual.request_notice.setText(message)
        self.log.append("CONTROL_REQUEST", message)

    @Slot(str)
    def start_action(self, name: str) -> None:
        now = time.monotonic()
        self.log.append("CONTROL_CLICK", name)
        try:
            if not self.connected:
                raise ValueError("Connection lost")
            if self.raw_confirmation is not None:
                raise ValueError("RAW 승인 대기 중")
            if self.position.reserved:
                raise ValueError('POSITION 작업/UNKNOWN: 펌웨어 상태 재동기화 필요')
            # The action context reserves priority immediately. busy belongs to
            # the existing transaction and is NOT cleared, cancelled or bypassed.
            self.control.start(name, now)
            if self.registers.model.active:
                self.registers.model.stop("Manual Control 우선 — 진단 추적 중단; 이전 결과 보존")
            self.request_notice(f"접수: {name} / PRECHECK — " +
                                ("기존 Serial request busy: 응답 완료 대기" if self.busy else "새 T211 사전검사 대기") +
                                " / Auto polling 일시 정지")
        except ValueError as exc:
            self.faults.record("COMMAND_REJECTED", str(exc))
            self.request_notice(f"접수 거부: {name} — {exc}")
        self.refresh_control_status(now)

    @Slot(str, float)
    def handle_action_written(self, name: str, written_at: float) -> None:
        if name == 'POSITION_MOVE':
            self.position.message = 'SERIAL_WRITTEN T102 / ACK 대기 — 완료 아님'
            return
        elapsed = max(0, written_at - self.control.started) * 1000
        self.request_notice(f"SERIAL_WRITTEN: {name} / 클릭→write {elapsed:.0f} ms / ACK 대기, 완료 아님")

    @Slot()
    def reconcile_status(self) -> None:
        try:
            if self.busy or not self.connected or self.position.execution or self.position.phase != 'IDLE':
                raise ValueError("연결과 현재 UART/POSITION 요청 완료를 확인하세요")
            self.control.reconcile(time.monotonic())
        except ValueError as exc:
            self.log.append("ERROR", str(exc))

    @Slot(bool)
    def confirm_action(self, approved: bool) -> None:
        self.control.confirm(approved, time.monotonic())
        self.refresh_control_status(time.monotonic())

    @Slot(object)
    def handle_ack(self, data: dict[str, Any]) -> None:
        if not self.connected:
            return
        self.control.ack(data, time.monotonic())
        if data.get("ok") is False:
            self.faults.record("COMMAND_REJECTED", data)
        self.request_notice("ACK_ACCEPTED — FSM 완료 대기" if self.control.phase == "RUNNING" else self.control.message)
        self.refresh_control_status(time.monotonic())
        if self.control.result == "UNKNOWN":
            self.disconnect_port()

    @Slot(str)
    def handle_failure(self, message: str) -> None:
        self.faults.record("UART_TIMEOUT" if "timeout" in message.lower() else "UART_FAILURE", message)
        if self.control.active:
            self.control.finish("UNKNOWN", message + " — 물리적 정지/토크 OFF 확인 불가", time.monotonic())
        # Block immediately on failure, before the worker finally closes the port.
        self.connection_changed(False, "Communication failure: " + message)
        self.refresh_control_status(time.monotonic())

    @Slot(str)
    def start_position(self, kind: str) -> None:
        now = time.monotonic()
        try:
            if self.raw_confirmation is not None:
                raise ValueError('RAW 승인 대기 중')
            if kind == 'load':
                values = self.position.load_feedback(now)
                for field, value in zip(self.position_panel.inputs.values(), values):
                    field.setText(format(value, '.12g'))
            elif kind == 'refresh':
                self.position.reconcile(self.control, now)
            else:
                if self.registers.model.active:
                    raise ValueError('Register Diagnostics 완료 후 요청하세요')
                if kind == 'resume' and self.position.state != 'STOPPED_HOLD':
                    raise ValueError('Resume은 STOPPED_HOLD에서만 가능; 새 T102 목표 필요')
                request_kind = 'move' if kind == 'resume' else kind
                values = self.position_panel.values() if request_kind == 'move' else (self.position_panel.speed.value(),) if request_kind == 'speed' else ()
                single = self.position_panel.single_joint.currentData() if request_kind == 'move' else None
                if single is not None:
                    values = self.position.single_target(single, values[single], now)
                    for field, value in zip(self.position_panel.inputs.values(), values):
                        field.setText(format(value, '.12g'))
                self.position.start(request_kind, values, self.control, now, resume=kind=='resume', single_joint=single)
            self.log.append('POSITION_REQUEST', kind + ' / ' + self.position.message)
        except ValueError as exc:
            self.position.message = '접수 거부: ' + str(exc)
            self.log.append('ERROR', self.position.message)
        self.refresh_control_status(now)

    def schedule_position(self, now: float) -> bool:
        request = self.position.request(self.control, now)
        if isinstance(request, PositionRequest):
            if self.worker is None or not self.worker.submit_position(request):
                self.position.fail('Worker 요청 등록 실패; 재전송 없음')
            else:
                if request.kind == 'move':
                    self.control.park_verified = False
                self.busy = True
                self.send_not_before = now+.2
                self.command.ready(False)
        elif isinstance(request, int):
            if not self.send_command(json.dumps({'T':request}), internal=True, best_effort=True):
                self.position.fail('상태 요청 등록 실패')
        return request is not None or self.position.phase != 'IDLE' or self.position.execution

    @Slot(object, float)
    def handle_position_ack(self, data: dict, received_at: float) -> None:
        if self.connected:
            self.position.ack(data, received_at)
            self.log.append('POSITION_ACK', json.dumps(data) + ' / 완료 아님')
            self.refresh_control_status(time.monotonic())

    def closeEvent(self, event: QCloseEvent) -> None:
        self.closing = True
        self.timer.stop()
        self.disconnect_port()
        if self.worker is not None or self.scanner is not None or self.tracking.writer is not None:
            event.ignore()  # finish asynchronously; never terminate a running QThread
        else:
            event.accept()
