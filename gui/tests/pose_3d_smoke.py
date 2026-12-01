"""Offscreen interaction/rendering check; no UART or physical accuracy claim."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtGui import QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QPushButton
from app.widgets.pose_view import PoseView
from samples import T221

app = QApplication([])
view = PoseView()
view.resize(1150, 650)
view.show()
view.update_response(T221)
app.processEvents()
canvas = view.canvas
assert canvas.pose.fk is not None
assert view.table.item(1, 2).text() == '1703/2386'
assert view.table.item(4, 0).text() == 'Wrist roll'
assert 'x=' in view.joints.text()
assert not canvas.grab().isNull()
QTest.mousePress(canvas, Qt.MouseButton.LeftButton, pos=QPoint(100, 100))
QTest.mouseMove(canvas, QPoint(150, 130))
QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton, pos=QPoint(150, 130))
assert canvas.azimuth != -45 and canvas.elevation != 25
wheel = QWheelEvent(QPointF(100, 100), QPointF(100, 100), QPoint(), QPoint(0, 120),
                    Qt.MouseButton.NoButton, Qt.KeyboardModifier.NoModifier,
                    Qt.ScrollPhase.NoScrollPhase, False)
app.sendEvent(canvas, wheel)
assert canvas.zoom > 1
view.findChild(QPushButton).click()
assert (canvas.azimuth, canvas.elevation, canvas.zoom) == (-45, 25, 1)
view.received_at -= 3
view.refresh_age()
assert canvas.stale and view.table.item(0, 5).text() == 'STALE'
assert not canvas.grab().isNull()
raw = list(T221['positions']); raw[4] = 0
view.update_response({**T221, 'positions': raw})
assert canvas.pose is not None and canvas.pose.fk is None
assert 'unavailable' in view.joints.text()
assert 'FK INVALID' in view.table.item(0, 5).text()
assert not canvas.grab().isNull()
view.update_response({**T221, 'positions': [4096]*7})
assert canvas.pose is None and 'INVALID' in view.freshness.text()
view.update_response(T221)
view.grab().save('/tmp/roarm-pose-3d.png')
view.close()
app.processEvents()
print('3D Pose smoke passed: render, table, orbit, zoom, reset, stale, invalid FK/data')
