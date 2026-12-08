"""Degree inputs and explicit approval; no UART access."""
import math
from app.joint_mapper import to_joint_angles
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QFormLayout, QLabel, QLineEdit,
    QPushButton, QSpinBox, QMessageBox, QComboBox)
from app.position_move import NAMES, PositionController


class PositionPanel(QWidget):
    requested = Signal(str)
    approved = Signal(bool)

    def __init__(self) -> None:
        super().__init__()
        self.dialog = None
        layout = QVBoxLayout(self)
        self.summary = QLabel('NOT_READY'); self.summary.setWordWrap(True); layout.addWidget(self.summary)
        form = QFormLayout(); self.inputs = {}
        defaults = ('0','0','90','0','0','90')
        limits = ('-180..180','-90..90','0..180','-90..90','-180..180','61.5234375..298.4765625')
        for name, value, limit in zip(NAMES, defaults, limits):
            field=QLineEdit(value); field.setToolTip(limit+' degree; firmware raw/float32 경계 추가 검사')
            self.inputs[name]=field; form.addRow(name.title()+' (deg)',field)
        layout.addLayout(form)
        self.single_joint = QComboBox()
        self.single_joint.addItem('전체 관절 입력 사용', None)
        for index, name in enumerate(NAMES):
            self.single_joint.addItem(f'{name}만 변경 — 나머지는 최신 T221 유지', index)
        layout.addWidget(self.single_joint)
        hint = QLabel('단일 관절 모드: 선택 관절 입력만 사용합니다. 나머지는 T221에서 구성하고 승인 후 재검사합니다. Shoulder 잔류 오차를 강제로 보정하지 않습니다.')
        hint.setWordWrap(True); layout.addWidget(hint)
        self.feedback = QLabel('T221: 미수신'); self.feedback.setWordWrap(True); layout.addWidget(self.feedback)
        self.buttons = {}
        for name,label in (('load','현재 T221 관절값 불러오기'),('refresh','Refresh Speed / Reconcile T211 + T240 + T241'),
                           ('move','MOVE / Retarget'),('resume','Resume — 새 T102 목표'),('stop','Deceleration STOP — E-Stop 아님')):
            button=QPushButton(label);button.clicked.connect(lambda checked=False,n=name:self.requested.emit(n))
            self.buttons[name]=button;layout.addWidget(button)
        self.buttons['stop'].setStyleSheet('background:#a34212;color:white;font-weight:bold;padding:8px;')
        self.readiness=QLabel('Application NOT_READY / UNKNOWN');self.readiness.setWordWrap(True);layout.addWidget(self.readiness)
        self.current_speed=QLabel('현재 속도: 미조회');layout.addWidget(self.current_speed)
        self.speed=QSpinBox();self.speed.setRange(10,300);self.speed.setValue(100)
        self.speed.setPrefix('설정 입력: ');self.speed.setSuffix(' counts/s');layout.addWidget(self.speed)
        button=QPushButton('Set Speed (DISARMED only)');button.clicked.connect(lambda:self.requested.emit('speed'))
        self.buttons['speed']=button;layout.addWidget(button)
        hint=QLabel('속도는 RAM에만 저장되며 재부팅 시 초기화됩니다. 입력값은 현재 속도가 아닙니다.\n'
                    'MOVE는 일회성 명령입니다. STOPPED_HOLD는 Torque OFF가 아닙니다.\n'
                    '출력 게이트 OFF / 초기화·Calibration 미완료 시 실행 불가. 소프트웨어 STOP은 하드웨어 E-Stop이 아닙니다.')
        hint.setWordWrap(True);layout.addWidget(hint)
        self.message=QLabel();self.message.setWordWrap(True);layout.addWidget(self.message)
        layout.addStretch()

    def values(self) -> tuple[float, ...]:
        try: return tuple(float(self.inputs[n].text()) for n in NAMES)
        except ValueError as exc: raise ValueError('관절 입력은 degree 숫자여야 합니다') from exc

    def refresh(self, model: PositionController, control, now: float) -> None:
        status=control.status if model.connected and control.fresh(now) else {}
        self.readiness.setText(
            f"Initialization={status.get('initialization_complete', 'UNKNOWN')} / "
            f"Calibration={status.get('calibration_valid', 'UNKNOWN')} / "
            f"Bypass={status.get('calibration_bypass_active', 'UNKNOWN')}\n"
            + ('개발용 Calibration Bypass 활성 — 정식 보정 완료 아님\n' if status.get('calibration_bypass_active') is True else '') +
            f"Application {'READY' if status.get('application_ready') is True else 'NOT_READY'}: "
            f"{status.get('application_ready_reason', 'UNKNOWN')}")
        self.summary.setText(f'{model.state} / {model.phase} | Motor={control.status.get("state", "UNKNOWN")} | '
                             f'T211 {"FRESH" if control.fresh(now) else "STALE"}\n'
                             f'MOVE gate={model.cache.get(240, ({},0))[0].get("output_enabled", "UNKNOWN")} / '
                             f'STOP gate={model.cache.get(241, ({},0))[0].get("output_enabled", "UNKNOWN")}')
        for kind in ('move','resume','stop','speed'):
            reason=model.allowed('move' if kind=='resume' else kind,control,now)
            if kind=='resume' and model.state != 'STOPPED_HOLD':
                reason='Resume requires STOPPED_HOLD and a different T102 goal'
            self.buttons[kind].setEnabled(model.phase=='IDLE' and reason is None)
            self.buttons[kind].setToolTip(reason or '승인 전후 새 상태 조회 후 전송')
        self.buttons['refresh'].setEnabled(model.connected and model.phase=='IDLE' and not control.active)
        self.buttons['load'].setEnabled(model.connected and model.feedback is not None)
        if 240 in model.cache:
            data,at=model.cache[240];self.current_speed.setText(f'조회 속도: {data["max_speed"]} counts/s / age={max(0,now-at):.1f}s')
        else: self.current_speed.setText('현재 속도: 미조회 (입력값과 별개)')
        if model.feedback:
            data,at=model.feedback
            try:
                joints=', '.join(f'{name}={math.degrees(v):.3f}°' for name,v in zip(NAMES,to_joint_angles(tuple(data['positions'])).values()))
            except ValueError:
                joints='INVALID joint mapping — target load prohibited'
            age=now-at+data['oldest_age_us']/1e6
            self.feedback.setText(f'T221 {"FRESH" if 0<=age<=.5 else "STALE"}: raw={data["positions"]}\n'
                                  f'{joints}\nvelocity={data["velocities"]} / age={age:.3f}s')
        else: self.feedback.setText('T221: 유효 현재 피드백 없음')
        self.message.setText(model.message)

    def confirm(self, model: PositionController) -> None:
        if self.dialog is not None: return
        box=QMessageBox(QMessageBox.Icon.Warning,'POSITION 요청 승인',
            f'{model.kind.upper()} 요청을 승인하시겠습니까?\n'
            f'값: {model.values}'+ (' degree' if model.kind=='move' else '')+
            '\n로봇팔 이동/토크 유지 위험을 확인하세요. STOP은 물리 정지 보증이나 E-Stop이 아닙니다.',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,self)
        box.setDefaultButton(QMessageBox.StandardButton.No); self.dialog=box
        def done(result: int) -> None:
            self.dialog=None; self.approved.emit(result==QMessageBox.StandardButton.Yes);box.deleteLater()
        box.finished.connect(done);box.open()
