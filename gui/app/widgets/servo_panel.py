from datetime import datetime
import time
from typing import Any
from PySide6.QtWidgets import (QAbstractItemView, QGroupBox, QHeaderView, QLabel,
                               QTableWidget, QTableWidgetItem, QVBoxLayout)
from app.protocol import SERVO_IDS


class ServoPanel(QGroupBox):
    def __init__(self) -> None:
        super().__init__("Servo Feedback — raw counts / raw velocity")
        layout = QVBoxLayout(self)
        self.info = QLabel("미수신 — 개별 서보 통신 상태는 펌웨어에서 제공하지 않음")
        self.info.setWordWrap(True)
        layout.addWidget(self.info)
        self.table = QTableWidget(7, 5)
        self.table.setHorizontalHeaderLabels(["ID", "Raw Position", "Raw Velocity", "Host 수신 시각", "유효성/통신"])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        layout.addWidget(self.table)
        self.received: float | None = None
        self.age_us = 0
        self.invalidate("UNKNOWN")

    def invalidate(self, reason: str) -> None:
        self.received = None
        self.snapshot_failed = False
        self.info.setText(reason + " — 개별 서보 통신 상태 미제공")
        for row, servo_id in enumerate(SERVO_IDS):
            for col, value in enumerate((str(servo_id), "—", "—", "—", reason)):
                self.table.setItem(row, col, QTableWidgetItem(value))

    def update_response(self, data: dict[str, Any]) -> None:
        if data == {"T":221, "ok":False, "error":"raw_feedback_unavailable"}:
            self.snapshot_failed = True
            if self.received is None:
                self.info.setText("WAITING_FOR_FEEDBACK: raw_feedback_unavailable; motor fault not inferred")
            else:
                self.refresh_age()
            return
        self.snapshot_failed = False
        if data.get("ok") is not True:
            self.invalidate(data.get("error", "INVALID"))
            return
        self.received = time.monotonic()
        self.age_us = data["oldest_age_us"]
        stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        for row, servo_id in enumerate(data["servo_ids"]):
            values = (servo_id, data["positions"][row], data["velocities"][row], stamp,
                      "snapshot valid / 개별 통신 미제공")
            for column, value in enumerate(values):
                self.table.setItem(row, column, QTableWidgetItem(str(value)))
        self.refresh_age()

    def refresh_age(self) -> None:
        if self.received is None:
            return
        elapsed = time.monotonic() - self.received
        self.info.setText(("raw_feedback_unavailable — previous snapshot / " if self.snapshot_failed else "") + f"수신 후 {elapsed:.1f}s | firmware oldest_age_us={self.age_us} | 마지막 스냅샷; 현재 유효성 미확인")
        if elapsed > 2 or self.snapshot_failed:
            for row in range(7):
                self.table.item(row, 4).setText("STALE / previous snapshot, 현재 통신 미확인")
