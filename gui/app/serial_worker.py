"""All port discovery and serial I/O run outside the GUI thread."""
import queue
import json
import threading
import time
from typing import Callable
import serial
from serial.tools import list_ports
from PySide6.QtCore import QThread, Signal
from app.protocol import LineDecoder, RequestGate, encode_command, validate_response
from app.manual_control import ApprovedAction, parse_ack


class PortScanner(QThread):
    ports = Signal(object)
    error = Signal(str)

    def run(self) -> None:
        try:
            self.ports.emit([(p.device, p.description) for p in list_ports.comports()])
        except Exception as exc:
            self.error.emit(str(exc))


class SerialWorker(QThread):
    connection = Signal(bool, str)
    event = Signal(str, str)
    response = Signal(object)
    response_timed = Signal(object, float)
    result = Signal(str)
    idle = Signal()
    action_ack = Signal(object)
    action_written = Signal(str, float)
    failure = Signal(str)

    def __init__(self, port: str, baudrate: int, timeout: float = 2.0,
                 serial_factory: Callable[..., serial.Serial] = serial.Serial) -> None:
        super().__init__()
        self.port, self.baudrate = port, baudrate
        self.serial_factory = serial_factory
        self.gate = RequestGate(timeout)
        self.commands: queue.Queue[str | ApprovedAction] = queue.Queue(maxsize=1)
        self.stopping = threading.Event()
        self.accepting = threading.Event()

    def submit(self, text: str) -> bool:
        """Thread-safe bounded mailbox; revalidated at the final write boundary."""
        if type(text) is not str or not self.accepting.is_set() or self.stopping.is_set():
            return False
        try:
            self.commands.put_nowait(text)
            return True
        except queue.Full:
            return False

    def stop(self) -> None:
        self.accepting.clear()
        self.stopping.set()

    def submit_action(self, action: ApprovedAction) -> bool:
        if type(action) is not ApprovedAction:
            return False
        if not self.accepting.is_set() or self.stopping.is_set():
            return False
        try:
            self.commands.put_nowait(action)
            return True
        except queue.Full:
            return False

    def run(self) -> None:
        port = None
        decoder = LineDecoder()
        awaiting_action = False
        requested_sequence = 0
        requested_type = 'detailed'
        requested_run = 0
        used_actions: set[ApprovedAction] = set()
        try:
            port = self.serial_factory(port=self.port, baudrate=self.baudrate,
                                       timeout=0.05, write_timeout=0.5,
                                       exclusive=True)
            self.gate.connect()
            self.accepting.set()
            self.connection.emit(True, f"Connected: {self.port} @ {self.baudrate}")
            # No automatic commands, reset toggles, or input flush on opening.
            while not self.stopping.is_set():
                if self.gate.pending is None:
                    try:
                        text = self.commands.get_nowait()
                    except queue.Empty:
                        pass
                    else:
                        try:
                            if type(text) is ApprovedAction:
                                if text in used_actions:
                                    raise ValueError("Duplicate action authorization")
                                command, wire = text.encode(time.monotonic())
                                used_actions.add(text)
                            else:
                                command, wire = encode_command(text, register_access=True)
                                query = json.loads(wire)
                                requested_sequence = query.get('seq', 0)
                                requested_type = query.get('record_type', 'detailed')
                                requested_run = query.get('run', 0)
                        except ValueError as exc:
                            if type(text) is ApprovedAction:
                                raise  # No silent action retry after failed authorization.
                            self.event.emit("ERROR", str(exc))
                            self.result.emit(f"전송 차단: {exc}")
                            self.idle.emit()
                        else:
                            awaiting_action = type(text) is ApprovedAction
                            if awaiting_action:
                                self.gate.begin_action(command, time.monotonic())
                            else:
                                self.gate.begin(command, time.monotonic())
                            if self.stopping.is_set():
                                break
                            if port.write(wire) != len(wire):
                                raise serial.SerialException("Incomplete serial write")
                            if awaiting_action:
                                self.action_written.emit(text.name, time.monotonic())
                            self.event.emit("TX", wire.decode().strip())
                            self.result.emit(f"T{command} 전송 완료 / 응답 대기")
                expired = self.gate.expired(time.monotonic())
                if expired is not None:
                    raise TimeoutError(f"T{expired} response timeout; 연결 종료, 자동 조회 OFF")
                chunk = port.read(min(max(port.in_waiting, 1), 4096))
                expired = self.gate.expired(time.monotonic())
                if expired is not None:
                    raise TimeoutError(f"T{expired} response timeout; 연결 종료, 자동 조회 OFF")
                for event in decoder.feed(chunk):
                    self.event.emit({"json": "RX", "log": "ESP-IDF", "error": "ERROR"}[event.kind], event.text)
                    if event.data is None:
                        continue
                    data = event.data
                    if awaiting_action:
                        parse_ack(data, self.gate.pending)
                        awaiting_action = False
                        self.gate.pending = None
                        self.action_ack.emit(data)
                        self.result.emit("Action ACK 수신 — 실제 완료 아님")
                        self.idle.emit()
                        continue
                    if data.get("status") == "accepted" or data.get("T") in (210, 215, 217, 231):
                        raise ValueError("Unexpected/late action ACK; 연결 종료")
                    if "T" not in data:
                        if self.gate.receive(data, time.monotonic()) == "uncorrelated_error":
                            raise ValueError("T 없는 펌웨어 오류: 요청 상관관계 불명, 연결 종료")
                        continue  # accepted is never a completion/status update
                    try:
                        validate_response(data)
                    except ValueError as exc:
                        self.event.emit("ERROR", str(exc))
                        continue
                    # Only matching replies update panels; late/unsolicited lines stay in log.
                    if (self.gate.pending == 232 and data.get('T') == 232 and
                            requested_sequence and data.get('ok') is True and
                            data['sample']['seq'] != requested_sequence):
                        raise ValueError('T232 sequence mismatch; request correlation uncertain')
                    if self.gate.pending == 232 and data.get('T') == 232 and 'error' not in data:
                        if (data.get('record_type', 'detailed') != requested_type or
                                (requested_run and data.get('run') != requested_run)):
                            raise ValueError('T232 run/type mismatch; request correlation uncertain')
                    result = self.gate.receive(data, time.monotonic())
                    if result is not None:
                        self.response_timed.emit(data, time.monotonic())
                        self.response.emit(data)
                        self.result.emit(result)
                        self.idle.emit()
        except Exception as exc:
            self.failure.emit(f"{type(exc).__name__}: {exc}")
            self.event.emit("ERROR", f"{type(exc).__name__}: {exc}")
            self.result.emit(f"통신 실패: {exc}")
        finally:
            self.accepting.clear()
            pending = self.gate.disconnect()
            if pending is not None:
                self.result.emit(f"T{pending} 취소: 연결 종료")
            decoder.reset()
            if port is not None:
                try:
                    port.close()
                except Exception as exc:
                    self.event.emit("ERROR", f"Port close: {exc}")
            self.connection.emit(False, "Disconnected — 표시 데이터는 현재 상태가 아닙니다")
