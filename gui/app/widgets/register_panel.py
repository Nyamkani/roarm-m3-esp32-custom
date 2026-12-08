"""T233 view embedded in Servo Feedback; values are raw, never synthesized."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QAbstractItemView, QComboBox, QGroupBox, QHBoxLayout,
                               QApplication, QFileDialog, QMessageBox, QLabel, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)
from app.register_diagnostics import DISPLAY_FIELDS, RegisterReadAll


class RegisterPanel(QGroupBox):
    read_requested = Signal(int)
    refresh_requested = Signal()
    read_all_requested = Signal()

    def __init__(self) -> None:
        super().__init__('ST3215 Register Diagnostics — read only')
        self.model = RegisterReadAll()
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
        buttons = QHBoxLayout()
        self.read_all = QPushButton('Read All (ID11–17)')
        self.read_all.clicked.connect(self.read_all_requested.emit)
        self.cancel = QPushButton('Cancel')
        self.cancel.clicked.connect(self.model.cancel)
        self.save = QPushButton('Save JSON')
        self.save.clicked.connect(self.save_json)
        self.copy = QPushButton('Copy All')
        self.copy.clicked.connect(lambda: QApplication.clipboard().setText(self.model.export_json()))
        for button in (self.read_all, self.cancel, self.save, self.copy):
            buttons.addWidget(button)
        layout.addLayout(buttons)
        self.progress = QLabel()
        self.progress.setWordWrap(True)
        layout.addWidget(self.progress)
        self.summary = QTableWidget(7, 8)
        self.summary.setHorizontalHeaderLabels(['ID', 'Status', 'Offset raw', 'Offset', 'Lock', 'Present', 'Goal', 'Torque'])
        self.summary.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        layout.addWidget(self.summary)
        self.info = QLabel()
        self.info.setWordWrap(True)
        layout.addWidget(self.info)
        note = QLabel('Goal Position은 조회 시점의 레지스터 값입니다. HOME/PARK 당시 값이 아닙니다.\n'
                      'Offset은 펌웨어 부호 해석값이며 나머지는 raw입니다. 부호/단위는 펌웨어 문서 참조. velocity_limit: 미지원.')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.table = QTableWidget(len(DISPLAY_FIELDS) + 2, 3)
        self.table.setHorizontalHeaderLabels(['Register', 'Raw / 오류', '측정 시각 (ESP µs)'])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        layout.addWidget(self.table)

    def refresh(self, control: object, now: float) -> None:
        m = self.model
        reason = m.blocked(control, now)
        self.read.setEnabled(not m.active and not reason)
        self.read_all.setEnabled(not m.active and not reason)
        self.cancel.setEnabled(m.active)
        self.save.setEnabled(bool(m.attempts))
        self.copy.setEnabled(bool(m.attempts))
        success = sum(e['status'] == 'COMPLETE' for e in m.results.values())
        failure = sum(e['status'] != 'COMPLETE' for e in m.results.values())
        self.progress.setText(f'{m.batch_status} | 현재 ID {m.servo_id} | 결과 {len(m.results)}/7 | 성공 {success} / 실패 {failure} (재시도 중 결과 포함)')
        for row, servo_id in enumerate(range(11, 18)):
            entry = m.results.get(servo_id, {})
            # Mismatched responses remain in the export for diagnosis, never
            # present their values as measurements of the requested servo.
            values = (entry.get('response') or {}).get('values', {}) if entry.get('status') not in ('UNKNOWN', 'CANCELLED') else {}
            cells = [servo_id, entry.get('status', 'NOT_READ')] + [values.get(k) for k in
                     ('position_offset_raw', 'position_offset', 'eeprom_lock', 'present_position', 'goal_position', 'torque_enable')]
            for col, value in enumerate(cells):
                item = QTableWidgetItem('N/A' if value is None else str(value))
                item.setToolTip(entry.get('reason', ''))
                self.summary.setItem(row, col, item)
        self.servo_id.setEnabled(not m.active)
        self.refresh_status.setEnabled(control.connected and not control.active and not m.active)
        snapshot = m.snapshot or {}
        label = '조회 결과 (측정 시점)' if m.current else '이전 결과 — 현재 조회 결과 아님'
        self.info.setText(f'{m.phase}: {m.message}\n{reason}\n'
                          f"{label} | ID={snapshot.get('id', '—')} | Request Seq={snapshot.get('request_seq', '—')} | "
                          f"Status={snapshot.get('status', 'N/A')} | 완료 µs={snapshot.get('completed_us', '—')}\n"
                          f"Position Offset Encoding: {snapshot.get('position_offset_encoding', 'NOT_READ')}")
        for row, key in enumerate([*DISPLAY_FIELDS, 'velocity_limit']):
            value = snapshot.get('values', {}).get(key)
            error = snapshot.get('errors', {}).get(key, 'NOT_READ')
            for col, text in enumerate((key, str(value) if value is not None else f'N/A ({error})',
                                       str(snapshot.get('sampled_us', {}).get(key, 'N/A')))):
                self.table.setItem(row, col, QTableWidgetItem(text))
        for col, text in enumerate(('position_offset_encoding', snapshot.get('position_offset_encoding', 'NOT_READ'), 'N/A')):
            self.table.setItem(len(DISPLAY_FIELDS) + 1, col, QTableWidgetItem(text))

    def save_json(self) -> None:
        from datetime import datetime
        from pathlib import Path
        name = 't233_' + datetime.now().astimezone().strftime('%Y%m%d_%H%M%S') + '.json'
        path, _ = QFileDialog.getSaveFileName(self, 'Save T233 results', name, 'JSON (*.json)')
        if path:
            try:
                Path(path).write_text(self.model.export_json() + '\n', encoding='utf-8')
            except OSError as exc:
                QMessageBox.warning(self, '저장 실패', str(exc))
