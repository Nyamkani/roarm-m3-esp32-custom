"""Actual MainWindow + SerialWorker + FakeSerial, no UART device."""
from pathlib import Path
import json, sys, time
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_position_move import motor, reply
from samples import T221

app=QApplication([])
errors=[]
sys.excepthook=lambda *args:errors.append(args)
with patch.object(MainWindow,'refresh_ports'):
    w=MainWindow()
w.timer.stop();w.control_tabs.setCurrentWidget(w.position_scroll);w.show()
w.position_panel.confirm=lambda model:None
port=FakeSerial(); seen=0; firmware='IDLE'; motor_state='DISARMED'; gate=False; speed=100

def pump(condition, timeout=8):
    global seen,firmware,speed
    end=time.monotonic()+timeout
    while not condition() and time.monotonic()<end:
        app.processEvents();w.tick()
        while seen<len(port.writes):
            data=json.loads(port.writes[seen]);seen+=1;t=data['T']
            if t==211: result=motor(motor_state)
            elif t==221:result=T221
            elif t==240:
                if 'max_speed' in data:speed=data['max_speed']
                result=reply(240,firmware,gate,'CONFIGURED' if 'max_speed' in data else 'QUERY',max_speed=speed)
            elif t==241:
                if 'cmd' in data:firmware='STOP_REQUESTED'
                result=reply(241,firmware,gate,'ACCEPTED' if 'cmd' in data else 'QUERY')
            elif t==102:firmware='RUNNING';result={'ok':True,'status':'accepted'}
            else:raise AssertionError(data)
            port.feed(json.dumps(result).encode()+b'\n')
        time.sleep(.005)
    app.processEvents()
    assert condition(),(w.position.phase,w.position.state,w.position.message,errors)
    assert not errors,errors

def refresh():
    w.start_position('refresh');pump(lambda:w.position.phase=='IDLE' and not w.busy)

def approve(kind):
    w.start_position(kind);pump(lambda:w.position.phase=='CONFIRM')
    w.position.confirm(True,time.monotonic());pump(lambda:w.position.phase=='IDLE' and not w.busy)

try:
    w.connection.port.addItem('Fake serial','fake')
    with patch('app.main_window.SerialWorker',side_effect=lambda *a:SerialWorker(*a,serial_factory=lambda **kw:port)):
        w.connect_port()
    pump(lambda:w.connected)
    assert port.writes==[]
    refresh();assert not w.position_panel.buttons['move'].isEnabled()
    w.position_panel.speed.setValue(200);approve('speed')
    assert speed==200 and '200' in w.position_panel.current_speed.text()
    motor_state='ARMED';refresh();assert not w.position_panel.buttons['move'].isEnabled()
    gate=True;refresh();approve('move')
    pump(lambda:w.position.state=='RUNNING')
    assert all(not b.isEnabled() for b in w.manual.buttons.values())
    w.start_action('park');assert not w.control.active
    pump(lambda:w.position.feedback is not None)
    w.start_position('load');assert '접수 거부' not in w.position.message
    approve('stop')
    for stage in ('STOPPING','SETTLING','STOPPED_HOLD'):
        firmware=stage;pump(lambda:w.position.state==stage)
    assert not w.position.execution
    # Real Resume button reaches two-stage T102 authorization, never old-goal replay.
    w.position_panel.inputs['base'].setText('20')
    assert w.position_panel.buttons['resume'].isEnabled()
    w.position_panel.buttons['resume'].click()
    pump(lambda:w.position.phase=='CONFIRM')
    w.position.confirm(True,time.monotonic())
    pump(lambda:w.position.phase=='IDLE' and not w.busy)
    pump(lambda:w.position.state=='RUNNING')
    firmware='SETTLED';pump(lambda:w.position.state=='SETTLED')
    assert not w.position.execution
    w.grab().save('/tmp/roarm-position-move-active.png')
    commands=[json.loads(x) for x in port.writes]
    assert sum(x['T']==102 for x in commands)==2
    assert sum(x.get('cmd')==1 and x['T']==241 for x in commands)==1
    assert not any(x['T'] in (0,210,215,217) for x in commands)
    w.position.fail('simulated unknown');w.disconnect_port();pump(lambda:w.worker is None)
    assert w.position.state=='UNKNOWN'
    w.grab().save('/tmp/roarm-position-move-gui.png')
    print('PASS Offscreen GUI: speed / two-stage MOVE / single-write ACK / live T221 / STOP stages / new-goal Resume to SETTLED / manual exclusion / UNKNOWN disconnect')
finally:
    w.close()
    until=time.monotonic()+2
    while w.worker is not None and time.monotonic()<until:app.processEvents();time.sleep(.005)
