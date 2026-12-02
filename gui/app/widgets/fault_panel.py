"""Fault summary, immutable event history and read-only diagnostic readbacks."""
import json
from PySide6.QtWidgets import QLabel, QPlainTextEdit, QSplitter, QVBoxLayout, QWidget
from PySide6.QtCore import Qt
from app.fault_monitor import FaultMonitor
from app.manual_control import ManualController


class FaultPanel(QWidget):
    def __init__(self) -> None:
        super().__init__()
        layout = QVBoxLayout(self)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        split = QSplitter(Qt.Orientation.Vertical)
        self.details, self.history = QPlainTextEdit(), QPlainTextEdit()
        for view in (self.details, self.history):
            view.setReadOnly(True)
            split.addWidget(view)
        layout.addWidget(split)

    def refresh(self, monitor: FaultMonitor, control: ManualController, report: dict, now: float) -> None:
        s = monitor.status
        recovery = (s.get('state') in ('ERROR','FAULT_HOLD') or s.get('operation_status') == 'FAILED' or control.requires_reconcile)
        review = str(recovery) if control.fresh(now) else 'UNKNOWN — 최신 상태 재조회 필요'
        self.summary.setText(f"Connection: {monitor.connected} / T211 {'FRESH' if control.fresh(now) else 'STALE/UNKNOWN'}\n"
                             f"FSM: {s.get('state','UNKNOWN')} | {s.get('operation','UNKNOWN')} / {s.get('operation_status','UNKNOWN')}\n"
                             f"First event: {monitor.first_at} | Latest event: {monitor.last_at}\n"
                             f"Recovery/review required: {review} (자동 Recovery/OFF 없음)\n"
                             f"Last ESP-IDF ERROR: {monitor.last_error}")
        detail = {'current_T211':s,'previous_normal_T211':monitor.previous_normal,
                  'last_HOME_T229_historical_possible':monitor.home,'last_valid_T221_historical':monitor.snapshot,
                  'fault_diagnostics_non_atomic_historical_possible':report}
        text = json.dumps(detail, ensure_ascii=False, indent=2)
        if self.details.toPlainText() != text:
            self.details.setPlainText(text)
        text = '\n'.join(json.dumps(e,ensure_ascii=False) for e in monitor.events)
        if self.history.toPlainText() != text:
            self.history.setPlainText(text)
