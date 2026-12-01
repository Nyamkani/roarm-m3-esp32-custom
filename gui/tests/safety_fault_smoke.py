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


from samples import OTHERS
from app.manual_control import ApprovedAction
try:
    until(lambda:w.scanner is None)
    w.connection.port.addItem('Fake','fake');w.connection.port.setCurrentIndex(w.connection.port.count()-1)
    with patch('app.main_window.SerialWorker',side_effect=lambda p,b,t:SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    until(lambda:w.connected)
    w.command.poll211.setChecked(True)
    write({'T':211});reply(status('ARMED'))
    w.refresh_control_status(time.monotonic())
    assert not w.safety.stop.isEnabled() and not w.safety.abort.isEnabled()
    before=list(port.writes)
    w.safety.stop.click();w.safety.abort.click();app.processEvents()
    assert port.writes==before
    assert 'Firmware support required' in w.safety.info.text()
    w.handle_response(status('HOMING','HOME','RUNNING',home_id13_last_verified='ON',home_phase='MOVE_BASE'))
    assert not w.safety.abort.isEnabled()  # HOMING + historical ID13 ON is insufficient
    w.handle_response(status('ARMED'))
    assert json.loads(ApprovedAction('off',time.monotonic()+1).encode(time.monotonic())[1])=={'T':215,'cmd':0}
    w.handle_response({'T':221,'ok':False,'error':'raw_feedback_unavailable'})
    assert not w.fault_banner.isVisible()
    w.handle_log('ESP-IDF','E (123) Motor: fixture error')
    w.next_poll[211]=0
    error=status('ERROR','HOME','FAILED')
    write({'T':211});reply(error)
    assert w.fault_banner.isVisible()
    assert w.faults.previous_normal['state']=='ARMED'
    assert w.faults.events[-1]['type']=='HOME_FAILED'
    write({'T':211});reply(error)
    write({'T':222});reply(next(x for x in OTHERS if x['T']==222))
    home=next(x for x in OTHERS if x['T']==229)
    write({'T':229});reply({**home,'state':'ERROR','operation_status':'FAILED'})
    assert w.diagnostics.report['collection'].startswith('COLLECTED')
    assert not w.diagnostics.pending and w.diagnostics.waiting is None
    assert w.control.phase=='IDLE'  # standalone fault monitoring, no manual action needed
    w.next_poll[211]=0
    write({'T':211});reply(error)  # ERROR stays monitored, no repeated collection
    assert not w.diagnostics.pending
    assert w.next_poll[211] > time.monotonic()+.8  # idle polling minimum 1 second
    w.next_poll[211]=0
    write({'T':211});reply(status('FAULT_HOLD','HOME','INTERRUPTED'))
    assert any(e['type']=='FAULT_HOLD' for e in w.faults.events)
    w.refresh_control_status(time.monotonic())
    assert 'FAULT_HOLD' in w.fault_panel.summary.text()
    w.control_tabs.setCurrentWidget(w.manual);app.processEvents()
    w.grab().save('/tmp/roarm-safety.png')
    assert not any('cmd' in json.loads(x) or json.loads(x)['T']==0 for x in port.writes)
    w.handle_failure('UART response timeout fixture')
    assert any(e['type']=='UART_TIMEOUT' for e in w.faults.events)
    assert any(e['type']=='DISCONNECTED' for e in w.faults.events)
    assert 'Actual stop: NOT VERIFIED' in w.safety.info.text()
    assert 'Torque: UNKNOWN' in w.safety.info.text()
finally:
    w.close();until(lambda:w.worker is None and w.scanner is None);w.close()
print('Safety/Fault FakeSerial PASS: disabled STOP/T228 no writes, idle ERROR diagnostics/history, monitor resume, disconnect not stop')
