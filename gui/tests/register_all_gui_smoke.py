"""Real single Worker / FakeSerial, complete batch, Qt export and clipboard."""
from pathlib import Path
import sys, json, time, tempfile
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from test_register_diagnostics import acceptance, snapshot

app = QApplication([])
with patch.object(MainWindow, 'refresh_ports'):
    w = MainWindow()
w.timer.stop()
port = FakeSerial()

def until(condition):
    end = time.monotonic() + 3
    while not condition() and time.monotonic() < end:
        app.processEvents()
        time.sleep(.005)
    assert condition(), (w.registers.model.phase, port.writes)

def write(expected):
    before = len(port.writes)
    w.send_not_before = 0
    w.tick()
    until(lambda: len(port.writes) == before + 1)
    assert json.loads(port.writes[-1]) == expected

def reply(data):
    port.feed((json.dumps(data) + '\n').encode())
    until(lambda: not w.busy)

try:
    w.connection.port.addItem('Fake', 'fake')
    with patch('app.main_window.SerialWorker', side_effect=lambda p,b,t: SerialWorker(p,b,t,serial_factory=lambda **kw:port)):
        w.connect_port()
    until(lambda: w.connected)
    state = status('DISARMED', torque_off_verified=True)
    w.send_command('{"T":211}')
    until(lambda: len(port.writes) == 1)
    reply(state)
    w.registers.read_all.click()
    assert not w.registers.read_all.isEnabled()
    for servo_id in range(11,18):
        write({'T':211}); reply(state)
        write({'T':233, 'id':servo_id})
        a = acceptance(); a['id'] = servo_id; a['request_seq'] = servo_id
        reply(a)
        assert w.registers.model.servo_id == servo_id
        w.registers.model.next_due = 0
        write({'T':233})
        d = snapshot('FAILED' if servo_id == 13 else 'COMPLETE')
        d['id'], d['request_seq'] = servo_id, servo_id
        d['values']['position_offset'] = -12
        d['values']['position_offset_raw'] = 2060
        d['position_offset_encoding'] = 'STANDARD'
        reply(d)
    assert w.registers.model.batch_status == 'COMPLETED'
    assert len(w.registers.model.attempts) == 7
    assert w.registers.summary.item(0,3).text() == '-12'
    assert 'STANDARD' in w.registers.info.text()
    w.registers.copy.click()
    copied = json.loads(app.clipboard().text())
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'results.json'
        with patch('app.widgets.register_panel.QFileDialog.getSaveFileName', return_value=(str(path),'JSON')):
            w.registers.save.click()
        assert json.loads(path.read_text()) == copied
    assert [json.loads(x)['id'] for x in port.writes if 'id' in json.loads(x)] == list(range(11,18))
    w.registers.grab()
    w.disconnect_port()
    until(lambda: w.worker is None)
    assert len(w.registers.model.results) == 7
    print('Read All FakeSerial, Qt summary, Save JSON, Copy All: PASS')
finally:
    w.disconnect_port()
    until(lambda: w.worker is None)
    w.close()
