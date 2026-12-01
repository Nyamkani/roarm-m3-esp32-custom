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
from test_manual_regression import home229
UNAVAILABLE={'T':221,'ok':False,'error':'raw_feedback_unavailable'}
try:
    until(lambda:w.scanner is None)
    w.connection.port.addItem('Fake','fake');w.connection.port.setCurrentIndex(w.connection.port.count()-1)
    with patch('app.main_window.SerialWorker',side_effect=lambda p,b,t:SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    until(lambda:w.connected)
    # Missing feedback is not invented.
    w.pose.update_response(UNAVAILABLE)
    assert w.pose.canvas.pose is None and w.pose.data_state=='WAITING_FOR_FEEDBACK'
    warning = {**T221,'positions':[2047,1022,3075,3031,2048,2048,2044]}
    w.pose.update_response(warning)
    w.pose.update_response(UNAVAILABLE)
    assert w.pose.data_state=='JOINT_RANGE_WARNING' and w.pose.canvas.stale
    assert w.pose.canvas.pose.fk is None and w.pose.canvas.pose.diagnostic_fk is not None
    assert w.pose.canvas.grab() and w.pose.canvas.rendered_links==3
    w.command.poll211.setChecked(True);w.command.poll221.setChecked(True)
    world=status('ARMED')
    for name,command in [('park',{'T':210,'cmd':0}),('on',{'T':210,'cmd':1}),('full',{'T':217,'cmd':2})]:
        w.start_action(name)
        write({'T':211});reply(world)
        no_write();w.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
        write({'T':211});reply(world)
        write(command)
        no_write()  # ACK outstanding: no interleaved query.
        reply({'ok':True,'status':'accepted'})
        running=status('HOMING','HOME','RUNNING',home_phase='MOVE_BASE') if name=='full' else status('PARKING','PARK','RUNNING')
        if name=='on':
            world=status('ARMED','PARK','COMPLETED')
            write({'T':211});reply(world)
        else:
            w.control.next_poll[211]=0;w.next_poll[221]=0
            write({'T':211});reply(running)  # FSM wins over due T221.
            if name=='full':
                write({'T':229});reply(home229(True))
            w.control.next_poll={211:time.monotonic()+10,229:time.monotonic()+10}
            write({'T':221});reply(T221)
            old_pose=w.pose.canvas.pose; old_time=w.pose.received_at;old_stamp=w.pose.last_update
            w.next_poll[221]=0
            write({'T':221});reply(UNAVAILABLE)
            assert w.control.active and w.control.result=='PENDING'
            assert w.pose.canvas.pose is old_pose and w.pose.received_at==old_time and w.pose.last_update==old_stamp
            assert w.pose.canvas.stale and 'PREVIOUS' in w.pose.freshness.text()
            assert not w.pose.canvas.grab().isNull() and w.pose.canvas.rendered_links==3
            # Not an operation failure if best-effort submission cannot be registered.
            w.next_poll[221]=0
            with patch.object(w.worker,'submit',return_value=False):no_write()
            assert w.control.active and w.connected
            w.next_poll[221]=0
            write({'T':221});reply(T221)
            assert not w.pose.canvas.stale and w.pose.data_state=='FRESH'
            w.control.next_poll[211]=0
            world=status('ERROR','HOME','FAILED',home_phase='MOVE_BASE') if name=='full' else status('DISARMED','PARK','COMPLETED',torque_off_verified=True)
            if name=='full':
                w.handle_log('ESP-IDF','E (123) Motor: HOME diagnostic test error')
            write({'T':211});reply(world)
        assert w.control.result==('FAILED' if name=='full' else 'COMPLETED')
        write({'T':211});reply(world)  # Terminal state refresh, even when auto is not due.
        if name=='full':
            write({'T':222});reply(next(x for x in OTHERS if x['T']==222))
            write({'T':229});reply({**home229(True),'state':'ERROR','operation_status':'FAILED'})
            report=w.diagnostics.report
            assert report['collection'].startswith('COLLECTED')
            assert set(report['readbacks'])=={'211','222','229'}
            assert report['T211_at_failure']['operation_status']=='FAILED'
            assert report['last_successful_T221']['data']['positions']==T221['positions']
            assert report['esp_idf_errors_recent'] and report['T229_last_observed']['home_stage']==0
            assert 'HOME_DIAGNOSTIC' in w.log.text.toPlainText()
            assert sum(json.loads(x)==command for x in port.writes)==1
    w.next_poll={211:0,221:0}
    write({'T':211});reply(world)
    write({'T':221});reply(T221)
    # Normal polling recovered; no control commands introduced by collection.
    assert sum('cmd' in json.loads(x) for x in port.writes)==3
finally:
    w.close();until(lambda:w.worker is None and w.scanner is None);w.close()
print('Motion diagnostics FakeSerial PASS: PARK/HOME T221, snapshot retention/recovery, priority, ACK isolation, HOME read-only fault collection')
