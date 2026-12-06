"""Offscreen readiness display/permission integration. No real UART."""
from pathlib import Path
import sys,time
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from app.widgets.status_panel import StatusPanel
from test_position_move import motor,reply
app=QApplication([])
with patch.object(MainWindow,'refresh_ports'): w=MainWindow()
w.timer.stop();now=time.monotonic();w.control.connection(True,now);w.position.connection(True)
def feed(status):
    w.control.response(status,now);w.position.response(status,w.control,now)
    w.position_panel.refresh(w.position,w.control,now);w.manual.refresh(w.control,now)
w.position.response(reply(),w.control,now);w.position.response(reply(241),w.control,now)
feed(motor(application_ready=False,application_ready_reason='CALIBRATION_REQUIRED'))
assert not w.position_panel.buttons['move'].isEnabled()
assert 'CALIBRATION_REQUIRED' in w.position_panel.readiness.text()
feed(motor('DISARMED',application_ready=False,application_ready_reason='NOT_ARMED'))
assert w.manual.buttons['on'].isEnabled()
feed(motor(application_ready=False,application_ready_reason='HOME_REQUIRED'))
assert not w.position_panel.buttons['move'].isEnabled()
# Fresh post-FULL-HOME T211 grants GUI permission; GUI never derives it from history.
feed(motor(operation='HOME',operation_status='COMPLETED',application_ready=True,application_ready_reason='READY'))
assert w.position_panel.buttons['move'].isEnabled()
feed(motor(calibration_valid=False,calibration_bypass_active=True))
assert w.position_panel.buttons['move'].isEnabled()
assert '정식 보정 완료 아님' in w.position_panel.readiness.text()
assert 'Calibration=False' in w.position_panel.readiness.text()
feed(motor(calibration_valid=False,calibration_bypass_active=False))
assert not w.position_panel.buttons['move'].isEnabled()
view=StatusPanel()
view.update_response({'T':219,'initialization_status':'COMPLETED','calibration_bypass_active':True})
assert '정식 Calibration 아님' in view.initialization.text()
assert 'COMPLETED' in view.initialization.text()
for persisted,valid,reason in ((False,False,'NOT_FOUND'),(True,False,'MECHANICAL_UNVERIFIED'),(True,True,'VALID')):
    view.update_response(dict(T=220,persisted=persisted,calibration_valid=valid,record_verified=persisted,
        mechanical_reference_verified=valid,calibration_reason=reason))
    assert reason in view.calibration.text()
view.reset('disconnected');assert '무효' in view.calibration.text()
w.position.connection(False);w.position_panel.refresh(w.position,w.control,now)
assert 'NOT_READY' in w.position_panel.readiness.text()
w.close();view.close();app.processEvents()
print('PASS readiness offscreen: calibration distinction, post-HOME T211, MOVE blocking, manual independence, disconnect')
