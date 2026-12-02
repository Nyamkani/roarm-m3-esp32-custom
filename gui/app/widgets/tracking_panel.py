"""QPainter plots and background CSV export, using recorded data only."""
from typing import Any
from PySide6.QtCore import QPointF, QRectF, Qt, Signal, QThread
from PySide6.QtGui import QColor, QMouseEvent, QPainter, QPen, QWheelEvent
from PySide6.QtWidgets import (QComboBox, QCheckBox, QFileDialog, QHBoxLayout, QLabel,
    QMessageBox, QLineEdit, QPlainTextEdit, QPushButton, QSplitter, QTabWidget, QVBoxLayout, QWidget)
import json
from app.tracking import TrackingCapture, REASONS, phase_label, plot_value, write_csv


class TrackingPlot(QWidget):
    selected = Signal(object)

    def __init__(self, series: list[tuple[str, str]], unit: str) -> None:
        super().__init__()
        self.series = series
        self.unit = unit
        self.rows: list[dict[str, Any]] = []
        self.window: tuple[float, float] | None = None
        self.drag: tuple[float, tuple[float, float]] | None = None
        self.setMinimumSize(300, 220)
        self.setMouseTracking(True)

    def limits(self) -> tuple[float, float]:
        if self.window:
            return self.window
        if not self.rows:
            return (0, 1)
        return (self.rows[0]['timestamp_us']/1e6,
                max(self.rows[-1]['timestamp_us']/1e6, self.rows[0]['timestamp_us']/1e6 + .02))

    def reset(self) -> None:
        self.window = None
        self.update()

    def paintEvent(self, event: Any) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor('#111c29'))
        plot = QRectF(65, 65, max(1, self.width()-85), max(1, self.height()-105))
        lo, hi = self.limits()
        visible = [r for r in self.rows if lo <= r['timestamp_us']/1e6 <= hi]
        values = [v for r in visible for key, _ in self.series if (v := plot_value(r, key)) is not None]
        bottom, top = (min(values), max(values)) if values else (0, 1)
        margin = max(1, (top-bottom)*.1)
        bottom -= margin
        top += margin
        for i in range(5):
            y = plot.top() + plot.height()*i/4
            p.setPen(QColor('#344457'))
            p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            p.setPen(QColor('#c9d6e3'))
            p.drawText(QRectF(0, y-9, 59, 20), Qt.AlignmentFlag.AlignRight, f'{top-(top-bottom)*i/4:.1f}')
            t = lo + (hi-lo)*i/4
            origin = self.rows[0]['timestamp_us']/1e6 if self.rows else 0
            p.drawText(QRectF(plot.left()+plot.width()*i/4-25, plot.bottom()+5, 70, 22), f'{t-origin:.3f}')
        p.drawText(8, 18, self.unit + ' | x: record time Δs (ESP timestamp)')
        for i, (key, color) in enumerate(self.series):
            p.setPen(QColor(color))
            p.drawText(8 + (i % 2)*max(180, self.width()//2), 35 + (i//2)*15, key)
        p.save()
        p.setClipRect(plot)
        for key, color in self.series:
            p.setPen(QPen(QColor(color), 1.8))
            previous_by_type: dict[str, tuple[QPointF, dict[str, Any]]] = {}
            for row in visible:
                kind = row.get('record_type', 'detailed')
                previous = previous_by_type.get(kind)
                value = plot_value(row, key)
                if value is None:
                    previous_by_type.pop(kind, None)
                    continue
                point = QPointF(plot.left()+(row['timestamp_us']/1e6-lo)/(hi-lo)*plot.width(),
                                plot.bottom()-(value-bottom)/(top-bottom)*plot.height())
                # A live 2 Hz view skips firmware's 50 Hz records; do not invent
                # an oscillation trace by joining missing or invalid samples.
                if previous and row['seq'] == previous[1]['seq']+1 and not row.get('missing_before', False):
                    p.drawLine(previous[0], point)
                p.drawEllipse(point, 2.5, 2.5)
                if row['terminal']:
                    p.drawRect(QRectF(point.x()-4, point.y()-4, 8, 8))
                previous_by_type[kind] = (point, row)
        p.restore()
        p.setPen(QColor('#c9d6e3'))
        if not values:
            p.drawText(plot, Qt.AlignmentFlag.AlignCenter, 'No valid recorded values in this view')

    def wheelEvent(self, event: QWheelEvent) -> None:
        lo, hi = self.limits()
        ratio = max(0., min(1., (event.position().x()-65)/max(1, self.width()-85)))
        center = lo+(hi-lo)*ratio
        width = max(.001, min(1e9, (hi-lo)*(.8 if event.angleDelta().y() > 0 else 1.25)))
        self.window = (center-width*ratio, center+width*(1-ratio))
        self.update()

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton:
            self.drag = (event.position().x(), self.limits())

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        self.drag = None

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self.drag:
            x, (lo, hi) = self.drag
            delta = (event.position().x()-x)/max(1, self.width()-85)*(hi-lo)
            self.window = (lo-delta, hi-delta)
            self.update()
        if self.rows:
            lo, hi = self.limits()
            t = lo+(event.position().x()-65)/max(1, self.width()-85)*(hi-lo)
            self.selected.emit(min(self.rows, key=lambda r: abs(r['timestamp_us']/1e6-t)))


class CsvWriter(QThread):
    error = Signal(str)

    def __init__(self, path: str, rows: list[dict[str, Any]]) -> None:
        super().__init__()
        self.path, self.rows = path, rows
        self.failed = False

    def run(self) -> None:
        try:
            write_csv(self.path, self.rows)
        except Exception as exc:
            self.failed = True
            self.error.emit(str(exc))


class TrackingPanel(QWidget):
    export_finished = Signal()

    def __init__(self) -> None:
        super().__init__()
        self.capture = TrackingCapture()
        self.writer: CsvWriter | None = None
        self.connected = False
        self.live_deadline = 0.0
        layout = QVBoxLayout(self)
        note = QLabel('저장된 추종 진단 — 현재 자세/실제 Goal 레지스터가 아님.\n'
                      'Live ≤2 Hz는 샘플을 건너뜁니다. 진동 분석에는 종료 후 전체 다운로드를 사용하세요.')
        note.setWordWrap(True)
        layout.addWidget(note)
        controls = QHBoxLayout()
        self.latest = QPushButton('최신 T232')
        self.download = QPushButton('완료 / Fault 기록 받기')
        self.stop = QPushButton('조회 중지')
        self.live = QCheckBox('Live latest ≤2 Hz')
        for widget in (self.latest, self.download, self.stop, self.live):
            controls.addWidget(widget)
        layout.addLayout(controls)
        self.record_select = QComboBox()
        for label, value in [('Detailed · 20 ms', 'detailed'), ('Long-term · 3 s + events', 'long_term'), ('Merged · 두 기록 통합', 'merged')]:
            self.record_select.addItem(label, value)
        self.record_select.currentIndexChanged.connect(self.select_record_type)
        layout.addWidget(self.record_select)
        self.run_input = QLineEdit('0')
        self.run_input.setPlaceholderText('Run ID (0 = latest; previous_run은 아래 요약 참조)')
        layout.addWidget(QLabel('조회 Run ID · 0 = 최신 실행 / 이전 Fault는 previous_run으로 조회'))
        layout.addWidget(self.run_input)
        actions = QHBoxLayout()
        self.export = QPushButton('CSV 저장')
        reset = QPushButton('그래프 시점 복귀')
        self.clear = QPushButton('로컬 기록 지우기')
        for widget in (self.export, reset, self.clear):
            actions.addWidget(widget)
        layout.addLayout(actions)
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        layout.addWidget(self.summary)
        self.pause = QLabel('T232: 기존 요청 스케줄러 사용')
        self.pause.setWordWrap(True)
        layout.addWidget(self.pause)
        split = QSplitter(Qt.Orientation.Vertical)
        self.tabs = QTabWidget()
        definitions = [
            ('Position', [('final_goal', '#f6c85f'), ('commanded_goal', '#6cb4ff'),
                          ('last_tx_goal', '#c497ef'), ('present_position', '#5ce0ae')], 'counts'),
            ('Error', [('target_error', '#ff8f87'), ('tracking_error', '#6cb4ff')], 'signed counts'),
            ('Velocity', [('present_velocity', '#5ce0ae')], 'raw velocity'),
            ('Current', [('present_current', '#f6c85f')], 'raw current (not amperes)'),
        ]
        self.plots: list[TrackingPlot] = []
        for name, series, unit in definitions:
            plot = TrackingPlot(series, unit)
            plot.selected.connect(self.select_sample)
            self.plots.append(plot)
            self.tabs.addTab(plot, name)
        split.addWidget(self.tabs)
        self.details = QPlainTextEdit()
        self.details.setReadOnly(True)
        split.addWidget(self.details)
        split.setSizes([420, 150])
        layout.addWidget(split, 1)
        self.latest.clicked.connect(lambda: self.begin(False))
        self.download.clicked.connect(lambda: self.begin(True))
        self.stop.clicked.connect(self.cancel)
        self.clear.clicked.connect(self.clear_local)
        self.export.clicked.connect(self.save_csv)
        reset.clicked.connect(lambda: [p.reset() for p in self.plots])
        self.refresh()

    def begin(self, frozen: bool) -> None:
        try:
            run = int(self.run_input.text())
            if not 0 <= run <= 0xffffffff:
                raise ValueError()
        except ValueError:
            self.capture.message = 'Run ID는 0..4294967295 정수여야 합니다'
            self.refresh()
            return
        self.capture.requested_run = run
        if frozen:
            self.live.setChecked(False)
        self.capture.start(frozen, self.record_select.currentData())
        self.refresh()

    def select_record_type(self) -> None:
        self.capture.view_type = self.record_select.currentData()
        if self.capture.mode == 'IDLE':
            self.capture.record_type = 'detailed' if self.capture.view_type == 'merged' else self.capture.view_type
        for plot in self.plots:
            plot.rows = self.capture.rows()
            plot.reset()

    def cancel(self) -> None:
        self.live.setChecked(False)
        self.capture.stop()
        self.refresh()

    def connection(self, connected: bool) -> None:
        self.connected = connected
        self.live.setChecked(False)
        self.capture.connection(connected)
        self.refresh()

    def request(self, now: float) -> dict[str, Any] | None:
        if self.live.isChecked() and self.capture.mode == 'IDLE' and now >= self.live_deadline:
            self.capture.start()
            self.live_deadline = now+.5
        return self.capture.request(now)

    def response(self, data: dict[str, Any]) -> None:
        identity = self.capture.identity
        self.capture.response(data)
        if 'error' in data or self.capture.message.startswith('INCOMPLETE'):
            self.live.setChecked(False)
        for plot in self.plots:
            plot.rows = self.capture.rows()
            if identity != self.capture.identity:
                plot.window = None
            plot.update()
        if self.capture.rows():
            self.select_sample(self.capture.rows()[-1])
        self.refresh()

    def select_sample(self, s: dict[str, Any]) -> None:
        reason = REASONS[s['reason']] if 0 <= s['reason'] < len(REASONS) else 'UNKNOWN'
        self.details.setPlainText(f"ID{s['servo_id']} / {'HOME' if s['operation']==2 else 'PARK'} / "
            f"{phase_label(s)} (raw phase={s['phase']}, stage={s['stage']}) / {reason}\n"
            'Historical sample; last_tx_goal ≠ servo register readback.\n' + json.dumps(s, indent=2))

    def refresh(self) -> None:
        idle = self.capture.mode == 'IDLE'
        self.latest.setEnabled(self.connected and idle)
        self.download.setEnabled(self.connected and idle)
        self.live.setEnabled(self.connected and self.capture.mode not in ('DISCOVER', 'DUMP'))
        self.export.setEnabled((bool(self.capture.records) or bool(self.capture.archives)) and self.writer is None)
        self.clear.setEnabled(idle)
        self.record_select.setEnabled(idle)
        self.run_input.setEnabled(idle)
        meta = self.capture.meta
        rows = self.capture.rows('merged')
        operation = ('HOME' if rows[-1]['operation'] == 2 else 'PARK') if rows else '—'
        span = (rows[-1]['timestamp_us']-rows[0]['timestamp_us'])/1e6 if rows else 0
        self.summary.setText(f"{self.capture.message}\n"
            f"{'CONNECTED' if self.connected else 'OFFLINE'} | run={meta.get('run','—')} | "
            f"{operation} | Detailed={len(self.capture.rows('detailed'))} Long-term={len(self.capture.rows('long_term'))} | received span={span:.3f}s | "
            f"previous_run={meta.get('previous_run','—')} evicted_run={meta.get('evicted_run','—')} | "
            f"status={meta.get('status','legacy')} | type={meta.get('record_type','detailed')} | "
            f"start/end(us)={meta.get('start_us','—')} / {meta.get('end_us','—')} | "
            f"truncated={meta.get('truncated',False)} overwritten={meta.get('overwritten',0)} dropped={meta.get('dropped',0)} | "
            f"frozen={meta.get('frozen','—')} | stored={len(self.capture.records)} | "
            f"device seq={meta.get('oldest_seq','—')}..{meta.get('newest_seq','—')} | "
            f"{self.capture.download_status}\n"
            '점: 실제 수신 샘플 / 연속 seq만 연결 / invalid·30ms 초과 feedback은 그래프에서 제외\n'
            '휠: 확대/축소 · 드래그: 이동 · 마우스: 샘플 상세. FSM/PID 원인 자동 판정 없음.')

    def clear_local(self) -> None:
        if QMessageBox.question(self, '로컬 기록 삭제', 'CSV로 저장하지 않은 로컬 기록을 지울까요?\nESP32 frozen 기록은 변경되지 않습니다.') != QMessageBox.StandardButton.Yes:
            return
        self.capture.records.clear()
        self.capture.archives.clear()
        self.capture.download_states.clear()
        self.capture.identity = None
        self.capture.metas.clear()
        self.capture.download_status = 'NOT_DOWNLOADED'
        self.details.clear()
        for plot in self.plots:
            plot.rows = []
            plot.reset()
        self.refresh()

    def save_csv(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, 'T232 CSV 저장', 'position_tracking.csv', 'CSV (*.csv)')
        if not path or self.writer:
            return
        self.writer = CsvWriter(path, self.capture.export_rows())
        self.writer.error.connect(lambda message: QMessageBox.warning(self, 'CSV 저장 실패', message))
        self.writer.finished.connect(self.saved)
        self.writer.start()
        self.refresh()

    def saved(self) -> None:
        if self.writer:
            if not self.writer.failed:
                self.capture.message = 'CSV 저장 완료: ' + self.writer.path
            self.writer.deleteLater()
            self.writer = None
        self.refresh()
        self.export_finished.emit()
