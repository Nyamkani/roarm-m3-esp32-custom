"""Unsupported stop controls: deliberately no command signals or handlers."""
from PySide6.QtWidgets import QGroupBox, QLabel, QPushButton, QVBoxLayout
from app.manual_control import ManualController


class SafetyPanel(QGroupBox):
    def __init__(self) -> None:
        super().__init__('Stop / Safety — software is NOT hardware E-Stop')
        layout = QVBoxLayout(self)
        self.stop = QPushButton('STOP — NOT AVAILABLE')
        self.stop.setStyleSheet('QPushButton:disabled {background:#a81818; color:white; font-weight:bold; padding:12px;}')
        self.stop.setEnabled(False)
        layout.addWidget(self.stop)
        self.abort = QPushButton('HOME Hold Abort (Experimental)')
        self.abort.setEnabled(False)
        layout.addWidget(self.abort)
        self.info = QLabel()
        self.info.setWordWrap(True)
        layout.addWidget(self.info)
        warning = QLabel('T0 / T215 / Parking은 범용 Stop이 아닙니다. Torque OFF는 중력 낙하 위험.\n'
                         '하드웨어 E-Stop: 지원/배선 미확인. GUI·USB·UART와 독립적인 정지 수단 필요.')
        warning.setWordWrap(True)
        layout.addWidget(warning)

    def refresh(self, control: ManualController, now: float) -> None:
        s = control.status
        torque = ('OFF verified in fresh T211 snapshot' if control.fresh(now) and s.get('torque_off_verified') is True
                  else 'UNKNOWN — torque may remain ON')
        self.info.setText(f"NOT AVAILABLE — Firmware support required\n범용 정지 가능 상태: 없음 | FSM: {s.get('state','UNKNOWN')}\n"
                          'Last Stop request: — | Accepted: NOT REQUESTED | Actual stop: NOT VERIFIED\n'
                          f'Torque: {torque}\n'
                          f"T228 requires HOMING; observed phase={s.get('home_phase','UNKNOWN')}, ID13={s.get('home_id13_last_verified','UNKNOWN')}\n"
                          '비활성 사유: UART/Parameter FSM busy와 현재 ID13 토크를 원자적으로 검증할 조회가 없음. '
                          'accepted도 FAULT_HOLD 성공 보장이 아님.')
