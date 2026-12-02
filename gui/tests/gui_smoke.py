"""Run separately: QT_QPA_PLATFORM=offscreen python tests/gui_smoke.py.

Omit QT_QPA_PLATFORM in a graphical session for a short visible launch.
Uses no serial device and sends no hardware commands.
"""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from app.main_window import MainWindow
from samples import T211, T221, OTHERS

app = QApplication([])
window = MainWindow()
window.show()
window.feedback_tabs.setCurrentWidget(window.pose)
window.connected = True  # Exercise response routing without opening a port.
window.handle_response(T221)
assert window.pose.canvas.pose is not None
assert not window.pose.canvas.stale
assert not window.pose.canvas.grab().isNull()  # Exercise QPainter with a valid pose.
window.pose.received_at -= 3
window.pose.refresh_age()
assert window.pose.canvas.stale
assert 'STALE' in window.pose.freshness.text()
assert not window.pose.canvas.grab().isNull()
window.pose.update_response({"T": 221, "ok": False})
assert window.pose.canvas.pose is None
window.handle_response(T221)
window.connection_changed(False, "Smoke disconnect")
assert window.pose.canvas.pose is None
window.pose.update_response(T221)  # Leave sample visible during the smoke run.
assert not window.command.poll211.isChecked()
assert not window.command.poll221.isChecked()
assert not window.command.send_button.isEnabled()
window.status.update_response(T211)
assert 'ARMED' in window.status.labels['state'].text()
assert 'COMPLETED' in window.status.labels['operation_status'].text()
for sample in OTHERS:
    window.status.update_response(sample)
window.servo.update_response(T221)
assert window.servo.table.item(2, 1).text() == '2386'
window.servo.update_response({"T": 221, "ok": False, "error": "raw_feedback_unavailable"})
assert window.servo.table.item(2, 1).text() == '2386'  # keep previous snapshot on unavailable
assert 'previous snapshot' in window.servo.info.text()
window.status.reset("disconnected")
assert 'UNKNOWN' in window.status.labels['state'].text()
window.command.input.setText('{"T":210,"cmd":1}')
window.send_command(window.command.input.text())
assert '차단' in window.command.result.text()
QTimer.singleShot(1200, window.close)
QTimer.singleShot(5000, app.quit)
result = app.exec()
assert window.worker is None and window.scanner is None
assert not window.isVisible()
print(f"GUI smoke passed; platform={app.platformName()}; no serial connection")
sys.exit(result)
