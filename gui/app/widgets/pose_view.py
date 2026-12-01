"""QPainter orthographic 3D diagnostic view; no OpenGL or control commands."""
from datetime import datetime
import math
import time
from typing import Any
from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QColor, QMouseEvent, QPaintEvent, QPainter, QPen, QWheelEvent
from PySide6.QtWidgets import (QAbstractItemView, QGroupBox, QHeaderView, QLabel, QPushButton,
                               QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)
from app.kinematics import DEFAULT_CONFIG, DiagnosticPose, PoseConfig, calculate_pose, is_stale
from app.forward_kinematics import Vec3, add, scale
from app.joint_mapper import PoseError

JOINTS = (("Base yaw", "11", (0,)), ("Shoulder pitch", "12/13", (1, 2)),
          ("Elbow pitch", "14", (3,)), ("Wrist pitch", "15", (4,)),
          ("Wrist roll", "16", (5,)), ("Gripper coordinate", "17", (6,)))


class PoseCanvas(QWidget):
    render_failed = Signal(str)

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(280, 270)
        self.pose: DiagnosticPose | None = None
        self.stale = True
        self.rendered_links = 0
        self.render_error = ""
        self.empty_state = "WAITING_FOR_FEEDBACK"
        self.drag: QPointF | None = None
        self.reset_view()

    def reset_view(self) -> None:
        self.azimuth, self.elevation, self.zoom = -45.0, 25.0, 1.0
        self.update()

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton:
            self.drag = event.position()

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self.drag is not None:
            delta = event.position() - self.drag
            self.azimuth += delta.x() * .5
            self.elevation = max(-85., min(85., self.elevation + delta.y() * .5))
            self.drag = event.position()
            self.update()

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        self.drag = None

    def wheelEvent(self, event: QWheelEvent) -> None:
        self.zoom = max(.3, min(4., self.zoom * 1.15 ** (event.angleDelta().y()/120)))
        self.update()
        event.accept()

    def project(self, point: Vec3) -> tuple[QPointF, float]:
        a, e = math.radians(self.azimuth), math.radians(self.elevation)
        x, y, z = point
        z -= 130  # camera target only, not a robot/base height offset
        side = -math.sin(a)*x + math.cos(a)*y
        radial = math.cos(a)*x + math.sin(a)*y
        up = -math.sin(e)*radial + math.cos(e)*z
        depth = math.cos(e)*radial + math.sin(e)*z
        factor = min(self.width(), self.height()) / 850 * self.zoom
        return QPointF(self.width()/2 + factor*side, self.height()/2 - factor*up), depth

    def paintEvent(self, event: QPaintEvent) -> None:
        p = QPainter(self)
        self.rendered_links = 0
        try:
            self._draw(p)
        except Exception as exc:
            # Render errors are not encoder/FK errors. Keep the validated sample.
            self.render_error = f"{type(exc).__name__}: {exc}"
            p.fillRect(self.rect(), self.palette().base())
            p.setPen(self.palette().text().color())
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "RENDER_ERROR — " + self.render_error)
            self.rendered_links = 0
            self.render_failed.emit(self.render_error)
        finally:
            p.end()

    def _draw(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), self.palette().base())
        def line(a: Vec3, b: Vec3, color: str, width: float = 2, dashed: bool = False) -> None:
            p.setPen(QPen(QColor(color), width, Qt.PenStyle.DashLine if dashed else Qt.PenStyle.SolidLine))
            p.drawLine(self.project(a)[0], self.project(b)[0])
        for v in range(-300, 301, 100):
            line((v, -300, 0), (v, 300, 0), "#d5d5d5", 1)
            line((-300, v, 0), (300, v, 0), "#d5d5d5", 1)
        for name, end, color in (("X", (120, 0, 0), "#d24b40"), ("Y", (0, 120, 0), "#398a50"), ("Z", (0, 0, 120), "#427bd0")):
            line((0, 0, 0), end, color)
            p.drawText(self.project(end)[0] + QPointF(4, -4), name)
        pose = self.pose
        if pose is None or (pose.fk is None and pose.diagnostic_fk is None):
            p.setPen(self.palette().text().color())
            p.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, "3D unavailable — " + self.empty_state)
            return
        fk = pose.fk or pose.diagnostic_fk
        color = "#888888" if self.stale else ("#c57916" if not pose.mapper_valid else "#2589bb")
        links = list(zip(fk.points, fk.points[1:]))
        links.sort(key=lambda pair: sum(self.project(v)[1] for v in pair))
        for start, end in links:
            line(start, end, color, 5)
            self.rendered_links += 1
        for point in fk.points:
            p.setBrush(QColor(color))
            p.drawEllipse(self.project(point)[0], 4, 4)
        # Base yaw marker in XY, driven by ID11 even when endpoint is near the Z axis.
        b = pose.joints.base
        line((0, 0, 0), (100*math.cos(b), 100*math.sin(b), 0), color, 3)
        for i, frame in enumerate(fk.frames):
            frame_color = "#888888" if self.stale else ("#a15cb5" if frame.inferred else "#c58a35")
            line(frame.origin, add(frame.origin, scale(frame.axis, 42)), frame_color, 2, frame.inferred)
            p.setPen(QColor(frame_color))
            p.drawText(self.project(frame.origin)[0] + QPointF(8, -8 + (18 if i in (1, 5) else 0)), frame.name)
        # Explicit roll orientation marker, separate from firmware xyz (roll does not move xyz).
        line(fk.xyz, add(fk.xyz, scale(fk.roll_direction, 60)), color, 3)
        for a, b in fk.fingers:
            line(a, b, "#888888" if self.stale else "#b45fa0", 3, True)
        p.setPen(self.palette().text().color())
        p.drawText(8, 18, ("STALE — " if self.stale else "") + ("RAW-DERIVED ONLY — JOINT RANGE WARNING" if not pose.mapper_valid else ("last snapshot" if self.stale else "FRESH snapshot (not live guarantee)")))
        p.drawText(8, self.height()-8, "Drag: orbit | Wheel: zoom | * schematic tool axes/fingers")


class PoseView(QGroupBox):
    def __init__(self, config: PoseConfig = DEFAULT_CONFIG) -> None:
        super().__init__("Pose View — firmware-based 6-joint 3D diagnostics")
        self.config = config
        self.received_at: float | None = None
        self.last_update = "—"
        self.reason = "T221 미수신"
        self.request_result = "NOT_REQUESTED"
        self.snapshot_failed = False
        self.fsm_text = "FSM: UNKNOWN"
        layout = QVBoxLayout(self)
        warning = QLabel("Firmware xyz/t/r/g — not a calibrated 6D rigid pose.\n"
                         "Roll frame / fingers: schematic; normalized gripper coordinate is NOT aperture.")
        warning.setWordWrap(True)
        layout.addWidget(warning)
        split = QSplitter(Qt.Orientation.Horizontal)
        self.canvas = PoseCanvas()
        self.canvas.render_failed.connect(self._render_failed)
        split.addWidget(self.canvas)
        self.table = QTableWidget(6, 6)
        self.table.setHorizontalHeaderLabels(["Joint", "ID", "Raw", "Angle °", "Velocity raw", "Freshness"])
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.table.setMinimumWidth(350)
        split.addWidget(self.table)
        split.setSizes([700, 450])
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 1)
        layout.addWidget(split, 1)
        reset = QPushButton("Reset view")
        reset.clicked.connect(self.canvas.reset_view)
        layout.addWidget(reset)
        self.freshness, self.joints, self.pair = QLabel(), QLabel(), QLabel()
        for label in (self.freshness, self.joints, self.pair):
            label.setWordWrap(True)
            layout.addWidget(label)
        self.invalidate("T221 미수신")

    def invalidate(self, reason: str, state: str = "WAITING_FOR_FEEDBACK", received: bool = False) -> None:
        self.data_state = state
        if not received:
            self.received_at = None
            self.last_update = "—"
        self.reason = reason
        self.snapshot_failed = False
        if not received:
            self.request_result = "NOT_REQUESTED / " + reason
        self.canvas.pose = None
        self.canvas.render_error = ""
        self.joints.setText("FK xyz (mm): unavailable")
        self.pair.setText("Shoulder coupling: UNKNOWN")
        for row, (name, ids, _) in enumerate(JOINTS):
            for column, value in enumerate((name, ids, "—", "—", "—", "INVALID/UNKNOWN")):
                self.table.setItem(row, column, QTableWidgetItem(value))
        self.refresh_age()

    def _render_failed(self, reason: str) -> None:
        self.data_state = "RENDER_ERROR"
        self.reason = reason
        self.refresh_age(repaint=False)

    def update_response(self, data: dict[str, Any]) -> None:
        if data == {"T": 221, "ok": False, "error": "raw_feedback_unavailable"}:
            self.request_result = "FAILED: raw_feedback_unavailable (snapshot unavailable; motor fault not inferred)"
            self.snapshot_failed = True
            self.refresh_age()
            return
        self.snapshot_failed = False
        self.request_result = "SUCCESS" if data.get("ok") is True else "FAILED: " + str(data.get("error", "invalid response"))
        # Invalid structure still clears the model, unlike unavailable snapshot.
        self.canvas.render_error = ""
        try:
            pose = calculate_pose(data, self.config)
        except ValueError as exc:
            state = exc.state if isinstance(exc, PoseError) else "INVALID_FEEDBACK"
            self.request_result = "FAILED: " + str(exc)
            self.invalidate(str(exc), state, received=True)
            return
        self.received_at = time.monotonic()
        self.last_update = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.canvas.pose = pose
        self.data_state = "JOINT_RANGE_WARNING" if not pose.mapper_valid else ("FK_FAILED" if pose.fk is None else "FRESH")
        self.reason = pose.fk_error
        for row, ((name, ids, indices), angle) in enumerate(zip(JOINTS, pose.joints.values())):
            values = (name, ids, "/".join(str(pose.raw[i]) for i in indices), f"{math.degrees(angle):+.3f}" + (" raw-derived" if not pose.mapper_valid else ""),
                      "/".join(str(pose.velocities[i]) for i in indices), "")
            for column, value in enumerate(values):
                self.table.setItem(row, column, QTableWidgetItem(value))
        if pose.fk is None:
            self.joints.setText("FK xyz (mm): unavailable — " + pose.fk_error)
        else:
            x, y, z = pose.fk.xyz
            self.joints.setText(f"FK x={x:.3f}, y={y:.3f}, z={z:.3f} mm | "
                                f"t={pose.fk.t:.4f}, r={pose.fk.r:.4f}, g={pose.fk.g:.4f} rad | "
                                f"Gripper normalized coordinate={pose.fk.gripper_coordinate:.3f} (not width)")
        self.pair.setText(f"Shoulder: abs(raw12+raw13-4094)={pose.pair_error_counts} ≤ {self.config.shoulder_tolerance_counts}; angle from ID12")
        self.refresh_age()

    def refresh_age(self, repaint: bool = True) -> None:
        pose = self.canvas.pose
        age = pose.oldest_age_us if pose else 0
        self.canvas.stale = pose is None or self.snapshot_failed or is_stale(self.received_at, time.monotonic(), age, self.config.stale_seconds)
        if self.data_state in ("FRESH", "STALE"):
            self.data_state = "STALE" if self.canvas.stale else "FRESH"
        state = self.data_state
        self.canvas.empty_state = state
        elapsed_age = (age/1000 + max(0, time.monotonic()-self.received_at)*1000) if pose and self.received_at is not None else None
        model = "PREVIOUS snapshot — not current" if self.canvas.stale else "latest received snapshot — not live guarantee"
        self.freshness.setText(f"{self.fsm_text} | Last request: {self.request_result}\n"
                               f"Snapshot age(ms): {elapsed_age if elapsed_age is not None else '—'} | {model}\n"
                               f"{state} | age status={'STALE' if self.canvas.stale else 'FRESH'} {self.reason} | Last valid T221: {self.last_update}\n"
                               f"oldest_age_us={age if pose else '—'}; threshold={self.config.stale_seconds:g}s (device age + host elapsed)")
        if pose:
            for row in range(6):
                self.table.item(row, 5).setText(("STALE / " if self.canvas.stale and state != "STALE" else "") + state + (" / FK INVALID" if pose.fk is None else ""))
        if repaint:
            self.canvas.update()
