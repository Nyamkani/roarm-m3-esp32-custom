"""T233 view embedded in Servo Feedback; values are raw, never synthesized."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QGroupBox, QHBoxLayout,
                               QLabel, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)
from app.register_diagnostics import DISPLAY_FIELDS, RegisterDiagnostics


class RegisterPanel(QGroupBox):
    read_requested = Signal(int)
    refresh_requested = Signal()

    def __init__(self) -> None:
        super().__init__('ST3215 Register Diagnostics — read only')
        self.model = RegisterDiagnostics()
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        self.servo_id = QComboBox()
        for servo_id in range(11, 18):
            self.servo_id.addItem(f'ID{servo_id}', servo_id)
        self.servo_id.setCurrentIndex(3)
        self.read = QPushButton('Register Read')
        self.read.setEnabled(False)
        self.read.clicked.connect(lambda: self.read_requested.emit(self.servo_id.currentData()))
        self.refresh_status = QPushButton('상태 갱신 (T211)')
        self.refresh_status.clicked.connect(self.refresh_requested.emit)
        for widget in (self.servo_id, self.read, self.refresh_status):
            row.addWidget(widget)
        layout.addLayout(row)
        self.info = QLabel()
        self.info.setWordWrap(True)
        layout.addWidget(self.info)
        note = QLabel('Goal Position은 조회 시점의 레지스터 값입니다. HOME/PARK 당시 값이 아닙니다.\n'
                      '값은 unsigned raw입니다. 부호/단위는 펌웨어 문서 참조. velocity_limit: 미지원.')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QTableWidget(len(DISPLAY_FIELDS) + 1, 3)
        self.table.setHorizontalHeaderLabels(['Register', 'Raw / 오류', '측정 시각 (ESP µs)'])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.table)

    def refresh(self, control: object, now: float) -> None:
        m = self.model
        reason = m.blocked(control, now)
        self.read.setEnabled(not m.active and not reason)
        self.servo_id.setEnabled(not m.active)
        self.refresh_status.setEnabled(control.connected and not control.active and not m.active)
        snapshot = m.snapshot or {}
        label = '조회 결과 (측정 시점)' if m.current else '이전 결과 — 현재 조회 결과 아님'
        self.info.setText(f'{m.phase}: {m.message}\n{reason}\n'
                          f"{label} | ID={snapshot.get('id', '—')} | Request Seq={snapshot.get('request_seq', '—')} | "
                          f"Status={snapshot.get('status', 'N/A')} | 완료 µs={snapshot.get('completed_us', '—')}")
        for row, key in enumerate([*DISPLAY_FIELDS, 'velocity_limit']):
            value = snapshot.get('values', {}).get(key)
            error = snapshot.get('errors', {}).get(key, 'NOT_READ')
            for col, text in enumerate((key, str(value) if value is not None else f'N/A ({error})',
                                       str(snapshot.get('sampled_us', {}).get(key, 'N/A')))):
                self.table.setItem(row, col, QTableWidgetItem(text))
