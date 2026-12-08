"""Real MainWindow, confirmation dialog and Worker with FakeSerial only."""
import json, sys, time
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication, QMessageBox
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from samples import T211
app=QApplication([])
errors=[];sys.excepthook=lambda *a:errors.append(a)
with patch.object(MainWindow,'refresh_ports'): w=MainWindow()
w.timer.stop();w.show();port=FakeSerial()
def pump(condition):
    end=time.monotonic()+3
    while not condition() and time.monotonic()<end:
        app.processEvents();time.sleep(.005)
    assert condition(),(errors,w.command.result.text())
    assert not errors,errors
try:
    w.connection.port.addItem('Fake','fake')
    with patch('app.main_window.SerialWorker',side_effect=lambda *a:SerialWorker(*a,serial_factory=lambda **kw:port)):
        w.connect_port()
    pump(lambda:w.connected)
    for count in (1,2):
        w.send_not_before=0
        w.send_raw_command('{"T":210,"cmd":1}')
        assert w.raw_confirmation is not None
        w.start_action('on');assert not w.control.active
        w.start_position('refresh');assert w.position.phase=='IDLE'
        w.tick();assert len(port.writes)==count-1
        w.raw_confirmation.done(QMessageBox.StandardButton.Yes)
        pump(lambda:len(port.writes)==count)
        assert w.position.uncertain
        port.feed(b'{"ok":true,"status":"accepted"}\n')
        pump(lambda:not w.busy)
    w.send_not_before=0;w.send_raw_command('{"T":211}')
    pump(lambda:len(port.writes)==3)
    port.feed(json.dumps(T211).encode()+b'\n');pump(lambda:not w.busy)
    assert w.control.status_at is not None
    assert w.position.uncertain # ordinary status does not assert raw operation completion
    w.position.execution=True;w.send_raw_command('{"T":0}')
    assert w.raw_confirmation is None and len(port.writes)==3
    w.position.execution=False
    w.grab().save('/tmp/roarm-raw-gui.png')
    print('PASS RAW UNKNOWN repeated write, confirmation reservation, read sync, active-FSM exclusion')
finally:
    w.disconnect_port();pump(lambda:w.worker is None);w.close()
