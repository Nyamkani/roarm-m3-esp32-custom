import json
from datetime import datetime
from typing import Any
from PySide6.QtWidgets import (QFormLayout, QGroupBox, QLabel, QPlainTextEdit,
                               QTabWidget, QVBoxLayout)
from app.protocol import COMMANDS, STATUS_FIELDS, home_phase


class StatusPanel(QGroupBox):
    def __init__(self) -> None:
        super().__init__("Status — 수신 스냅샷 (실시간 보장 없음)")
        layout = QVBoxLayout(self)
        form = QFormLayout()
        self.labels = {key: QLabel("UNKNOWN") for key in STATUS_FIELDS}
        for key, label in self.labels.items():
            label.setWordWrap(True)
            form.addRow(key, label)
        layout.addLayout(form)
        self.freshness = QLabel("T211: WAITING")
        layout.addWidget(self.freshness)
        self.initialization = QLabel("Initialization: UNKNOWN")
        self.calibration = QLabel("Calibration: 미조회")
        self.calibration.setWordWrap(True)
        layout.addWidget(self.initialization)
        layout.addWidget(self.calibration)
        self.tabs = QTabWidget()
        self.details: dict[int, QPlainTextEdit] = {}
        for command in COMMANDS:
            view = QPlainTextEdit()
            view.setReadOnly(True)
            view.setMaximumBlockCount(300)
            self.details[command] = view
            self.tabs.addTab(view, f"T{command}")
        layout.addWidget(self.tabs)
        layout.addWidget(QLabel("T222 fault / T230 scan: 과거 기록. 현재 토크 검증 아님."))

    def reset(self, reason: str) -> None:
        for label in self.labels.values():
            label.setText(f"UNKNOWN ({reason})")
        for view in self.details.values():
            view.clear()
        self.freshness.setText("T211: UNKNOWN")
        self.initialization.setText("Initialization: UNKNOWN")
        self.calibration.setText("Calibration: 이전 연결 정보 무효")

    def update_response(self, data: dict[str, Any]) -> None:
        command = data["T"]
        timestamp = datetime.now().astimezone().isoformat(timespec="seconds")
        note = ""
        if command == 222:
            note = "HOME policy + historical fault; 현재 토크 상태 아님\n"
        elif command == 230 and data.get("ok") is not False:
            note = "마지막 INIT scan; 현재 토크 상태 아님\n"
            for bit, servo_id in enumerate(data["servo_ids"]):
                torque = bool(data["torque_on_mask"] & (1 << bit))
                mismatch = bool(data["mode_mismatch_mask"] & (1 << bit))
                note += f"ID{servo_id}: scan torque_on={torque}, mode_mismatch={mismatch}\n"
            if not data["scan_verified"]:
                note += "UNVERIFIED: 위 mask 값은 신뢰할 수 없음\n"
        elif command == 229:
            note = "home_target_valid=false이면 targets는 유효 목표가 아님; ID13은 passive\n"
        self.details[command].setPlainText(timestamp + "\n" + note + json.dumps(data, ensure_ascii=False, indent=2))
        if data.get("ok") is False:
            if command == 211:
                for label in self.labels.values():
                    label.setText("UNKNOWN (T211 조회 실패)")
            return
        if command == 219:
            self.initialization.setText('Initialization: ' + data['initialization_status'] +
                ' / Calibration bypass=' + str(data.get('calibration_bypass_active', 'UNKNOWN')) +
                (' — 개발용, 정식 Calibration 아님' if data.get('calibration_bypass_active') is True else ''))
        if command == 220:
            self.calibration.setText(
                f"Calibration: persisted={data['persisted']} / record_verified={data['record_verified']} / "
                f"mechanical_verified={data.get('mechanical_reference_verified', 'UNKNOWN')} / "
                f"valid={data['calibration_valid']} / {data.get('calibration_reason', 'UNKNOWN')}\n"
                '저장 기록과 실제 기계적 보정 확인은 별도입니다. 등록 기능은 비활성입니다.')
        update = dict(data)
        if command == 229:
            update["home_phase"] = home_phase(data["home_phase_code"], data["home_stage"])
        # Primary status is always the same T211 snapshot used by Manual Control.
        # Other responses remain in their own detail tabs, never overwrite the FSM.
        if command == 211:
            for key in ("application_ready", "application_ready_reason", "calibration_bypass_active"):
                update.setdefault(key, "UNKNOWN")
            for key, label in self.labels.items():
                if key in update:
                    label.setText(f"{json.dumps(update[key], ensure_ascii=False)}  [T{command} {timestamp}]")
