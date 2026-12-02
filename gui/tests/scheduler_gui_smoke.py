"""Deterministic scheduler ticks + actual QThread/FakeSerial, no hardware."""
from pathlib import Path
import sys, time, json
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication, QMessageBox
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from samples import T221

app=QApplication([])
w=MainWindow(); w.timer.stop(); w.show()
port=FakeSerial(); errors=[]
def record(*args):
    errors.append(args);sys.__excepthook__(*args)
sys.excepthook=record

def until(condition):
    end=time.monotonic()+3
    while not condition() and time.monotonic()<end:
        app.processEvents();time.sleep(.005)
    assert not errors,errors
    assert condition(),(w.control.phase,w.control.message,port.writes)

def tick():
    w.send_not_before=0  # deterministic timer, do not wait 200 ms in this test
    w.tick()

def write(expected):
    n=len(port.writes);tick()
    until(lambda:len(port.writes)==n+1)
    assert json.loads(port.writes[-1])==expected

def reply(data):
    port.feed((json.dumps(data)+'\n').encode())
    until(lambda:not w.busy)

def no_write():
    n=len(port.writes);tick();app.processEvents();time.sleep(.02)
    assert len(port.writes)==n

try:
    until(lambda:w.scanner is None)
    w.connection.port.addItem('Fake','fake');w.connection.port.setCurrentIndex(w.connection.port.count()-1)
    with patch('app.main_window.SerialWorker',side_effect=lambda p,b,t:SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    until(lambda:w.connected)
    w.command.poll211.setChecked(True);w.command.poll221.setChecked(True)
    w.next_poll={211:0,221:0}
    write({'T':211});reply(status('DISARMED',torque_off_verified=True))
    write({'T':221})  # Outstanding auto request when the user clicks.
    w.manual.buttons['on'].click()
    assert w.control.active and w.control.phase=='PREFLIGHT'
    assert '접수:' in w.manual.request_notice.text()
    assert 'PRECHECK' in w.manual.progress.text()
    assert not any(b.isEnabled() for b in w.manual.buttons.values())
    w.start_action('park')
    assert 'Another manual operation active' in w.manual.request_notice.text()
    assert w.control.name=='on'
    no_write()  # Never discard the outstanding T221 or clear busy.
    reply(T221)
    assert w.pose.canvas.pose is not None
    w.next_poll={211:0,221:0}
    write({'T':211});reply(status('DISARMED',torque_off_verified=True))
    no_write();assert w.manual.dialog is not None
    for _ in range(4):no_write()  # both auto queries due, approval remains quiet
    w.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
    write({'T':211});reply(status('DISARMED',torque_off_verified=True))
    write({'T':210,'cmd':1})
    until(lambda:'SERIAL_WRITTEN' in w.manual.request_notice.text())
    assert '클릭→write' in w.manual.request_notice.text()
    reply({'ok':True,'status':'accepted'})
    assert w.control.phase=='RUNNING' and 'ACK_ACCEPTED' in w.manual.request_notice.text()
    w.control.next_poll[211]=time.monotonic()+10
    write({'T':221});reply(T221)  # Low-priority diagnostics allowed after ACK.
    w.control.next_poll[211]=0
    write({'T':211});reply(status('ARMED'))
    assert w.control.result=='COMPLETED'
    assert sum(json.loads(x)=={'T':210,'cmd':1} for x in port.writes)==1
    # Skipped auto work never formed a queue; just one due read at a time.
    assert w.worker.commands.empty() and w.worker.gate.pending is None
    w.next_poll={211:0,221:0}
    write({'T':211});reply(status('ARMED'))
    write({'T':221});reply(T221)
    assert w.command.poll211.isChecked() and w.command.poll221.isChecked()

    # Approval recheck changed state: no second action write; polling resumes.
    w.start_action('park');write({'T':211});reply(status('ARMED'))
    no_write();w.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
    write({'T':211});reply(status('DISARMED',torque_off_verified=True))
    assert w.control.result=='FAILED' and '전송 차단' in w.manual.progress.text()
    assert not any(json.loads(x)=={'T':210,'cmd':0} for x in port.writes)

    # Operation timeout preserves live UART and resumes enabled auto polling.
    w.start_action('on');w.control.deadline=time.monotonic()-1
    w.next_poll={211:0,221:0}
    write({'T':211});reply(status('DISARMED',torque_off_verified=True))
    assert w.control.result=='UNKNOWN' and w.connected
    write({'T':221});reply(T221)
    assert w.control.requires_reconcile
    w.start_action('on');assert 'UNKNOWN' in w.manual.request_notice.text()
    # Disconnect a queued preflight, without transmission/retry.
    w.control.requires_reconcile=False  # test fixture only, no production bypass
    w.start_action('on');w.disconnect_port()
    assert w.control.result=='UNKNOWN' and not w.control.active
    assert not any(b.isEnabled() for b in w.manual.buttons.values())
finally:
    w.close();until(lambda:w.worker is None and w.scanner is None);w.close()
assert port.closed
print('Scheduler/FakeSerial PASS: busy click accepted, priority, pause/resume, approval/recheck, single write, timeout/disconnect')
