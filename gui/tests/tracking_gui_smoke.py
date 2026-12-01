"""Real Qt/SerialWorker + FakeSerial; no physical port/motor access."""
from pathlib import Path
import csv
import json
import sys
import tempfile
import time
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication, QMessageBox
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from samples import T221, OTHERS
from tracking_samples import reply as tracking_reply, empty

app = QApplication([])
w = MainWindow(); w.timer.stop(); w.show()
port = FakeSerial(); errors = []
sys.excepthook = lambda *args: (errors.append(args), sys.__excepthook__(*args))


def until(condition):
    deadline = time.monotonic()+4
    while not condition() and time.monotonic() < deadline:
        app.processEvents(); time.sleep(.005)
    assert not errors, errors
    assert condition(), (w.control.phase, w.tracking.capture.message, port.writes)


def tick():
    w.send_not_before = 0
    w.tracking.capture.next_due = 0  # deterministic scheduling; no wall-clock wait
    w.tick()


def write(expected):
    count = len(port.writes); tick()
    until(lambda: len(port.writes) == count+1)
    assert json.loads(port.writes[-1]) == expected, (expected, port.writes[-1])


def respond(data):
    wire = (json.dumps(data)+'\r\n').encode()
    port.feed(wire[:31]); app.processEvents(); port.feed(wire[31:])
    until(lambda: not w.busy)


try:
    until(lambda: w.scanner is None)
    w.connection.port.addItem('Fake', 'fake'); w.connection.port.setCurrentIndex(w.connection.port.count()-1)
    with patch('app.main_window.SerialWorker', side_effect=lambda p,b,t: SerialWorker(p,b,t,serial_factory=lambda **kw: port)):
        w.connect_port()
    until(lambda: w.connected)
    tick(); assert not port.writes  # no T232 or motion command on connect
    w.feedback_tabs.setCurrentWidget(w.tracking_scroll)
    w.tracking.latest.click(); write({'T':232,'seq':0}); respond(empty())
    assert 'WAITING' in w.tracking.summary.text()
    w.command.poll211.setChecked(True); w.command.poll221.setChecked(True)
    w.tracking.download.click()
    write({'T':211}); respond(status('DISARMED', torque_off_verified=True))
    write({'T':221}); respond(T221)
    w.command.stop_polling()
    write({'T':232,'seq':0})
    # Preserve this outstanding response; no second UART transaction on click.
    w.start_action('on')
    before = len(port.writes); tick(); assert len(port.writes) == before
    respond(tracking_reply())
    write({'T':211}); respond(status('DISARMED', torque_off_verified=True))
    tick(); until(lambda: w.manual.dialog is not None)
    before = len(port.writes)
    for _ in range(3): tick(); app.processEvents()
    assert len(port.writes) == before
    w.manual.dialog.button(QMessageBox.StandardButton.No).click()
    assert w.control.result == 'CANCELLED'
    # Existing terminal handling resynchronizes T211 once, ahead of download.
    write({'T':211}); respond(status('DISARMED', torque_off_verified=True))
    for seq in (1,2,3):
        write({'T':232,'seq':seq}); respond(tracking_reply(seq, actual=2940+seq if seq < 3 else 2942))
    assert w.tracking.capture.download_status == 'COMPLETE'
    assert len(w.tracking.capture.records) == 3
    assert 'MOVE_ELBOW' in w.tracking.details.toPlainText()
    assert 'null' in w.tracking.details.toPlainText()
    app.processEvents()
    plot = w.tracking.plots[0]
    img = plot.grab().toImage()
    # Check trace-colored pixels inside the plot, not legend/axes only.
    colors = {'#5ce0ae', '#c497ef', '#6cb4ff', '#f6c85f'}
    pixels = sum(img.pixelColor(x,y).name() in colors
                 for x in range(65,img.width()-20) for y in range(65,img.height()-40))
    assert pixels > 20, pixels
    plot.window = (1.0, 1.05); plot.reset(); assert plot.window is None
    w.grab().save('/tmp/roarm-position-tracking.png')
    with tempfile.TemporaryDirectory() as directory:
        csv_path = str(Path(directory)/'tracking.csv')
        with patch('app.widgets.tracking_panel.QFileDialog.getSaveFileName', return_value=(csv_path,'CSV')):
            w.tracking.save_csv()
        until(lambda: w.tracking.writer is None)
        with open(csv_path, encoding='utf-8-sig', newline='') as stream:
            rows = list(csv.DictReader(stream))
        assert len(rows) == 3 and rows[-1]['target_error'] == '-15'
        assert rows[-1]['servo_goal_readback'] == 'null'
        assert rows[-1]['download_status'] == 'COMPLETE'
    # No arbitrary writes; only status/tracking requests despite manual click.
    assert all(json.loads(wire)['T'] in (211,221,232) for wire in port.writes)
    # Mock an already ACK-accepted HOME (no physical/action command is sent).
    w.control.name = 'full'; w.control.phase = 'ACK'; w.control.ended = None
    w.control.deadline = time.monotonic()+30
    w.control.ack({'ok':True,'status':'accepted'}, time.monotonic())
    w.tracking.latest.click()
    write({'T':211}); respond(status('HOMING', 'HOME', 'RUNNING'))
    write({'T':229}); respond(next(r for r in OTHERS if r['T'] == 229))
    w.control.next_poll = {211:time.monotonic()+10, 229:time.monotonic()+10}
    w.command.poll221.setChecked(True); w.next_poll[221] = 0
    write({'T':221}); respond(T221)
    w.next_poll[221] = time.monotonic()+10
    write({'T':232,'seq':0}); respond(tracking_reply())
    assert w.control.phase == 'RUNNING'  # T232 terminal is not HOME completion.
    w.command.stop_polling()
    w.control.finish('COMPLETED', 'Mock fixture complete', time.monotonic())
    write({'T':211}); respond(status('ARMED', 'HOME', 'COMPLETED'))
    w.tracking.download.click(); write({'T':232,'seq':0}); respond(tracking_reply())
    w.tracking.live.setChecked(True)
    w.disconnect_port(); until(lambda: w.worker is None)
    assert len(w.tracking.capture.records) == 3
    assert not w.tracking.live.isChecked()
    assert w.tracking.capture.download_status == 'INCOMPLETE'
    assert w.tracking.export.isEnabled()
finally:
    w.close(); until(lambda: w.worker is None and w.scanner is None and w.tracking.writer is None); w.close()
print('T232 Qt/FakeSerial PASS: empty/fragmented read, priority/pause/resume, frozen dump, actual traces, CSV, disconnect retention, no motion writes')
