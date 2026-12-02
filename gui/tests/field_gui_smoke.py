"""Actual Qt routing and field sample wireframe, no hardware."""
from pathlib import Path
import sys, time
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from PySide6.QtGui import QColor
from app.main_window import MainWindow
from app.widgets.pose_view import PoseView
from samples import T211, T221
from test_field_regression import FIELD_T221

app=QApplication([])
errors=[]
def record_error(*args):
    errors.append(args)
    sys.__excepthook__(*args)
sys.excepthook=record_error
view=PoseView(); view.resize(1150,650); view.show()
app.processEvents()
assert 'WAITING_FOR_FEEDBACK' in view.freshness.text(), view.freshness.text()
for sample in (T221, FIELD_T221):
    view.update_response(sample)
    pix=view.canvas.grab().toImage()
    assert view.canvas.pose.fk is not None
    assert view.canvas.rendered_links == 3
    # Actual blue arm pixels (grid and XYZ axes have different colors).
    blue=QColor('#2589bb').rgb()
    assert sum(pix.pixel(x,y)==blue for x in range(pix.width()) for y in range(pix.height())) > 30
    assert view.table.item(1,2).text() == '/'.join(map(str,sample['positions'][1:3]))
    assert view.last_update != '—' and not view.canvas.stale
view.received_at-=3; view.refresh_age()
assert view.data_state == 'STALE'
view.update_response(FIELD_T221)
assert view.data_state == 'FRESH'
raw=list(FIELD_T221['positions']);raw[2]+=100
view.update_response({**FIELD_T221,'positions':raw})
assert view.data_state == 'INVALID_SHOULDER_COUPLING'
assert view.last_update != '—'
view.received_at -= 3; view.refresh_age()
assert view.data_state == 'INVALID_SHOULDER_COUPLING'  # age never disguises invalid input
assert not view.canvas.pose
view.update_response({**FIELD_T221,'positions':[4096]*7})
assert view.data_state == 'INVALID_ENCODER'
raw=list(FIELD_T221['positions']); raw[4]=0
view.update_response({**FIELD_T221,'positions':raw})
assert view.data_state == 'FK_FAILED'
assert view.canvas.pose.fk is None
view.update_response(FIELD_T221)
with patch.object(view.canvas, '_draw', side_effect=RuntimeError('test painter failure')):
    view.canvas.grab()
assert view.data_state == 'RENDER_ERROR'
view.update_response(FIELD_T221); view.canvas.grab()
assert view.data_state == 'FRESH' and view.canvas.rendered_links==3
from test_parking_diagnostics import PARK
view.update_response(PARK)
pix=view.canvas.grab().toImage()
assert view.data_state=='JOINT_RANGE_WARNING'
assert view.canvas.pose.fk is None and view.canvas.pose.diagnostic_fk is not None
assert view.canvas.rendered_links==3
amber=QColor('#c57916').rgb()
assert sum(pix.pixel(x,y)==amber for x in range(pix.width()) for y in range(pix.height()))>30
assert 'raw-derived' in view.table.item(1,3).text()
view.received_at-=3;view.refresh_age()
assert view.canvas.stale and 'STALE' in view.freshness.text()
view.update_response(T221);view.canvas.grab()
assert view.data_state=='FRESH' and view.canvas.pose.mapper_valid
view.close()

# Exercise actual read button -> worker envelope -> timed response -> manual buttons.
class Transport:
    def __init__(self): self.sent=[]
    def submit(self,text): self.sent.append(text); return True
window=MainWindow();window.show()
while window.scanner is not None:
    app.processEvents();time.sleep(.005)
window.timer.stop()
window.connection_changed(True,'Mock connected')
transport=Transport();window.worker=transport
assert not window.manual.monitor.isChecked()
window.manual.monitor.setChecked(True)
assert window.command.poll211.isChecked()
window.command.stop_polling()
assert not window.manual.monitor.isChecked()
window.command.buttons[0].click()  # T211
assert transport.sent == ['{"T":211}']
window.handle_response(T211,time.monotonic());window.request_finished()
assert window.manual.buttons['park'].isEnabled()
assert window.control.status==T211 and window.control.phase=='IDLE'
from test_manual_regression import home229
window.handle_response(home229(True),time.monotonic())
assert 'ARMED' in window.status.labels['state'].text()
assert window.control.status==T211  # T229 cannot replace the shared T211 basis
window.handle_response(T211,time.monotonic()-2)  # GUI delay must not freshen a worker timestamp
assert not window.manual.buttons['park'].isEnabled()
window.control.status_at-=2;window.manual.refresh(window.control,time.monotonic())
assert not window.manual.buttons['park'].isEnabled()
window.command.poll221.setChecked(True)
window.send_not_before=0
window.command.buttons[0].click()
window.handle_response(T211,time.monotonic());window.request_finished()
assert window.manual.buttons['base'].isEnabled()
window.handle_response(FIELD_T221,time.monotonic())
assert window.pose.canvas.pose.raw == tuple(FIELD_T221['positions'])
assert window.servo.table.item(1,1).text()=='1697'
window.control.finish('UNKNOWN','test timeout',time.monotonic())
window.handle_response(T211,time.monotonic())
assert not window.manual.buttons['park'].isEnabled()  # ordinary read does not erase uncertainty
window.reconcile_status()
now=time.monotonic();assert window.control.request(now)==211
window.handle_response(T211,now)
assert window.control.request(now+.6)==211
window.handle_response(T211,now+.6)
window.manual.refresh(window.control,now+.6)
assert window.manual.buttons['park'].isEnabled()
assert window.control.result=='UNKNOWN'
window.handle_failure('mock UART error before close notification')
assert not window.control.connected and not window.connected
assert not any(b.isEnabled() for b in window.manual.buttons.values())
window.worker=None;window.close();app.processEvents()
assert not errors, errors
print('Field GUI smoke passed: real sample arm pixels/frames, states/recovery, read button/cache/buttons/reconcile')
