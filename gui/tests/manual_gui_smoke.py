"""Standalone QApplication test with real QThread + FakeSerial, no device I/O.
Run QT_QPA_PLATFORM=offscreen .venv/bin/python tests/manual_gui_smoke.py.
"""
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

app = QApplication([])
window = MainWindow()
window.show()
window.control_tabs.setCurrentWidget(window.manual)
port = FakeSerial()
failures = []
sys.excepthook = lambda *args: failures.append(args)


def until(condition, timeout=4):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(.005)
    assert condition(), (window.control.phase, window.control.message, port.writes)
    assert not failures, failures


def reply(data):
    port.feed(json.dumps(data).encode() + b'\n')


try:
    until(lambda: window.scanner is None)
    window.connection.port.addItem("Fake", "fake")
    window.connection.port.setCurrentIndex(window.connection.port.count() - 1)
    with patch("app.main_window.SerialWorker", side_effect=lambda p, b, t: SerialWorker(p, b, t, serial_factory=lambda **kw: port)):
        window.connect_port()
    until(lambda: window.connected)
    assert port.writes == []
    window.start_action("on")
    until(lambda: len(port.writes) == 1)
    assert port.writes[0] == b'{"T":211}\n'
    reply(status("DISARMED"))
    until(lambda: window.manual.dialog is not None)
    assert window.manual.dialog.defaultButton() == window.manual.dialog.button(QMessageBox.StandardButton.No)
    assert not any(button.isEnabled() for button in window.manual.buttons.values())
    window.manual.dialog.button(QMessageBox.StandardButton.Yes).click()
    until(lambda: len(port.writes) == 2)
    assert port.writes[1] == b'{"T":211}\n'
    reply(status("DISARMED"))
    until(lambda: len(port.writes) == 3)
    assert port.writes[2] == b'{"T":210,"cmd":1}\n'
    assert window.control.phase == "ACK"
    reply({"ok": True, "status": "accepted"})
    until(lambda: len(port.writes) == 4)
    assert window.control.result != "COMPLETED"
    reply(status("ARMED"))
    until(lambda: window.control.result == "COMPLETED")
    assert not window.command.poll211.isChecked()
    assert not window.command.poll221.isChecked()

    # No Park warning, default No, cancellation generates no action.
    window.start_action("off")
    until(lambda: len(port.writes) == 5)
    reply(status("ARMED"))
    until(lambda: window.manual.dialog is not None)
    assert "중력 낙하" in window.manual.dialog.text()
    window.manual.dialog.button(QMessageBox.StandardButton.No).click()
    until(lambda: window.control.result == "CANCELLED")
    assert len(port.writes) == 5

    # General JSON remains read-only, including before any write boundary.
    window.send_command('{"T":215,"cmd":0}')
    assert len(port.writes) == 5
    # Start pending work, simulate unplug; no automatic OFF or recovery.
    window.start_action("park")
    until(lambda: len(port.writes) == 6)
    port.unplugged = True
    until(lambda: window.worker is None)
    assert window.control.result == "UNKNOWN"
    assert all(b'"T":215' not in wire and b'"T":231' not in wire for wire in port.writes)
finally:
    window.close()
    until(lambda: window.worker is None and window.scanner is None)
    window.close()
assert port.closed
assert not failures, failures
print("Manual GUI + FakeSerial smoke passed: approval/recheck/ACK/completion/warning/cancel/unplug/no automatic OFF")
