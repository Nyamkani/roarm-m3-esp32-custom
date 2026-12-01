"""Real Qt scheduler + QThread + FakeSerial, continuous cycles with Auto T221."""
from pathlib import Path
import json
import sys
import time
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtWidgets import QApplication, QMessageBox
from app.main_window import MainWindow
from app.serial_worker import SerialWorker
from test_worker import FakeSerial
from test_manual_control import status
from test_manual_regression import done, home229
from samples import T221

app = QApplication([])
window = MainWindow()
window.show()
window.control_tabs.setCurrentWidget(window.manual)
port = FakeSerial()
processed = 0
home_count = 0
home_until = 0.0
world = status("DISARMED", torque_off_verified=True)
errors = []
def report_exception(*args):
    errors.append(args)
    sys.__excepthook__(*args)
sys.excepthook = report_exception


def pump():
    global processed, world, home_count, home_until
    app.processEvents()
    while processed < len(port.writes):
        request = json.loads(port.writes[processed])
        processed += 1
        t = request["T"]
        if t == 211:
            reply = status("HOMING", "HOME", "RUNNING", home_phase="MOVE_BASE") if time.monotonic() < home_until else world
        elif t == 221:
            reply = T221
        elif t == 229:
            reply = home229(time.monotonic() < home_until)
        else:
            assert (t, request["cmd"]) in ((210, 1), (210, 0), (217, 1), (217, 2))
            reply = {"ok": True, "status": "accepted"}
            if t == 210:
                world = status("ARMED", world["operation"], world["operation_status"]) if request["cmd"] else status("DISARMED", "PARK", "COMPLETED", torque_off_verified=True)
            else:
                world = done()
                home_count += 1
                home_until = time.monotonic() + (1.5 if home_count == 2 else 0)
        port.feed(json.dumps(reply).encode() + b'\n')
    time.sleep(.005)
    assert not errors, errors


def until(condition, timeout=6):
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        pump()
    assert condition(), (window.control.phase, window.control.result, window.control.message)


def run_action(name):
    until(lambda: not window.busy)
    window.start_action(name)
    until(lambda: window.manual.dialog is not None)
    assert window.control.name == name
    window.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
    until(lambda: window.control.phase == "DONE")
    assert window.control.result == "COMPLETED", window.control.message
    assert window.control.name is None and window.control.last_name == name
    until(lambda: not window.busy)
    window.manual.refresh(window.control, time.monotonic())


try:
    until(lambda: window.scanner is None)
    window.connection.port.addItem("Fake", "fake")
    window.connection.port.setCurrentIndex(window.connection.port.count()-1)
    with patch("app.main_window.SerialWorker", side_effect=lambda p, b, t: SerialWorker(p, b, t, serial_factory=lambda **kw: port)):
        window.connect_port()
    until(lambda: window.connected)
    window.reconcile_status()
    until(lambda: window.control.sync_phase == "IDLE" and window.control.status_at is not None)
    window.command.poll221.setChecked(True)
    window.command.period.setCurrentIndex(0)
    until(lambda: any(b'"T":221' in wire for wire in port.writes))
    for name in ("on", "park", "on", "full", "park", "on", "full"):
        run_action(name)
        if name == "full":
            assert window.manual.buttons["park"].isEnabled()
        # New policy pauses Auto T221 throughout the operation. Verify resume
        # before the next action instead of expecting polling during motion.
        polls = sum(b'"T":221' in wire for wire in port.writes)
        until(lambda: sum(b'"T":221' in wire for wire in port.writes) > polls)
    assert sum(b'"T":221' in w for w in port.writes) > 0
    assert sum(w == b'{"T":217,"cmd":2}\n' for w in port.writes) == 2
    assert window.worker is not None and window.connected

    # Timeout while the UART remains healthy; no disconnect or fabricated completion.
    until(lambda: not window.busy)
    window.start_action("base")
    until(lambda: window.manual.dialog is not None)
    window.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
    until(lambda: window.control.phase == "RUNNING")
    window.control.deadline = time.monotonic() - .01
    until(lambda: window.control.result == "UNKNOWN")
    assert window.connected and window.worker.isRunning()
    assert window.control.name is None and window.control.deadline is None
    assert window.control.requires_reconcile
    window.manual.refresh(window.control, time.monotonic())
    assert not any(b.isEnabled() for b in window.manual.buttons.values())
    until(lambda: not window.busy)
    window.reconcile_status()
    until(lambda: window.control.sync_phase == "IDLE" and not window.control.requires_reconcile)
    assert window.control.result == "UNKNOWN"  # Retain history, only sync current state.
    window.manual.refresh(window.control, time.monotonic())
    assert window.manual.buttons["park"].isEnabled()
    run_action("park")
    assert window.connected
finally:
    window.close()
    until(lambda: window.worker is None and window.scanner is None)
    window.close()
assert port.closed
print("Lifecycle Qt/FakeSerial PASS: continuous ARM/PARK/FULL, Auto T221, fast HOME, timeout/reconcile, no disconnect")
