"""Offscreen real Worker/Fake Serial scheduler and widget integration."""
from pathlib import Path
import sys, time, json
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from test_register_diagnostics import acceptance, snapshot
from samples import T221, OTHERS
from app.register_diagnostics import DISPLAY_FIELDS, FEEDBACK_FIELDS

app = QApplication([])
with patch.object(MainWindow, 'refresh_ports'):
    w = MainWindow()
w.timer.stop(); w.show()
port = FakeSerial()
errors = []
def record(*args):
    errors.append(args)
    sys.__excepthook__(*args)
sys.excepthook = record

def until(condition):
    end = time.monotonic() + 3
    while not condition() and time.monotonic() < end:
        app.processEvents(); time.sleep(.005)
    assert not errors, errors
    assert condition(), (w.registers.model.phase, port.writes)

def write(expected):
    before = len(port.writes)
    w.send_not_before = 0
    w.tick()
    until(lambda: len(port.writes) == before + 1)
    assert json.loads(port.writes[-1]) == expected, port.writes

def reply(d):
    port.feed((json.dumps(d) + '\n').encode())
    until(lambda: not w.busy)

try:
    w.connection.port.addItem('Fake', 'fake')
    with patch('app.main_window.SerialWorker', side_effect=lambda p,b,t: SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    until(lambda: w.connected)
    assert not w.registers.read.isEnabled()
    w.command.poll211.setChecked(True); w.command.poll221.setChecked(True)
    write({'T':211}); reply(status('DISARMED', torque_off_verified=True))
    assert w.registers.read.isEnabled()
    write({'T':221})
    w.registers.read.click()
    assert w.registers.model.phase == 'PRECHECK'
    assert not w.registers.read.isEnabled()
    before = len(port.writes)
    w.tick(); app.processEvents()
    assert len(port.writes) == before  # outstanding transaction is not cancelled
    reply(T221)
    # Auto state query outranks diagnostic start.
    w.next_poll[211] = 0
    write({'T':211}); reply(status('DISARMED', torque_off_verified=True))
    w.next_poll = {211:time.monotonic()+30, 221:time.monotonic()+30}
    write({'T':211}); reply(status('DISARMED', torque_off_verified=True))
    # T232 must not bypass diagnostic request/poll.
    with patch.object(w.tracking, 'request', return_value={'T':232,'seq':0}) as tracking:
        write({'T':233,'id':14}); reply(acceptance())
        assert w.registers.model.phase == 'POLL'
        w.registers.model.next_due = 0
        write({'T':233}); reply(snapshot())
        tracking.assert_not_called()
    assert w.registers.model.phase == 'COMPLETE'
    assert w.registers.table.item(1, 1).text() == '2927'
    assert 'UNSUPPORTED' in w.registers.table.item(len(DISPLAY_FIELDS), 1).text()
    w.servo.grab()  # real offscreen paint with full result table
    assert sum(json.loads(x) == {'T':233,'id':14} for x in port.writes) == 1
    assert not w.send_command('{"T":233,"id":14}')  # generic input cannot bypass
    # Existing T232 queue resumes after terminal result.
    with patch.object(w.tracking, 'request', return_value={'T':232,'seq':0}):
        write({'T':232,'seq':0})
    from tracking_samples import empty
    reply(empty())
    # Both added states, ID12/13 and new raw fields through the real Worker.
    w.command.stop_polling()
    for state, servo_id in (('ARMED',12), ('ERROR',13)):
        d=status(state, torque_off_verified=False, feedback_valid=False,
                 initialization_complete=False, move_allowed=False)
        # Simulate normal status query, including higher-priority ERROR readbacks.
        w.send_not_before=0
        assert w.send_command('{"T":211}')
        until(lambda:w.worker.gate.pending==211)
        reply(d)
        assert w.registers.read.isEnabled()
        w.registers.servo_id.setCurrentIndex(servo_id-11)
        w.registers.read.click()
        assert not w.registers.read.isEnabled()
        while w.diagnostics.pending:
            command=w.diagnostics.pending[0]
            write({'T':command})
            reply(d if command==211 else next(x for x in OTHERS if x['T']==command))
        write({'T':211}); reply(d)
        write({'T':233,'id':servo_id})
        a=acceptance(); a['id']=servo_id; reply(a)
        w.registers.model.next_due=0
        write({'T':233})
        result=snapshot(); result['id']=servo_id
        for i,field in enumerate(FEEDBACK_FIELDS): result['values'][field]=100+i
        reply(result)
        assert w.registers.model.snapshot['id']==servo_id
        for i,field in enumerate(FEEDBACK_FIELDS):
            assert w.registers.table.item(DISPLAY_FIELDS.index(field),1).text()==str(100+i)
    for state in ('HOMING','PARKING'):
        w.control.response(status(state),time.monotonic())
        w.registers.refresh(w.control,time.monotonic())
        assert not w.registers.read.isEnabled()
    w.control.response({'T':211,'ok':False,'error':'unavailable'},time.monotonic())
    w.registers.refresh(w.control,time.monotonic())
    assert not w.registers.read.isEnabled()
    # Fresh T211 then new diagnostic; control preempts before diagnostic submit.
    w.control.response(status('DISARMED', torque_off_verified=True), time.monotonic())
    w.start_register_read(14)
    w.start_action('on')
    assert not w.registers.model.active
    write({'T':211}); reply(status('DISARMED', torque_off_verified=True))
    assert w.control.phase == 'CONFIRM'
    w.confirm_action(False)
    w.disconnect_port()
    until(lambda: w.worker is None)
    assert w.registers.model.snapshot['values']['goal_position'] == 2927
    assert not w.registers.model.current
    assert not w.registers.read.isEnabled()
    assert all(json.loads(x)['T'] in (211,221,222,229,232,233) for x in port.writes)
    print('T233 offscreen / Fake Serial scheduling / preservation: PASS')
finally:
    w.disconnect_port()
    until(lambda: w.worker is None)
    w.close(); app.processEvents()
