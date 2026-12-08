"""Pure Python framing, strict read-only policy and firmware response decoding."""
from dataclasses import dataclass
import json
from typing import Any
from app.tracking import validate_tracking
from app.register_diagnostics import validate_registers
from app.position_move import validate_position_response

COMMANDS = {
    211: "Motor 상태", 219: "Initialization 상태", 220: "Calibration 정보",
    221: "Raw Encoder Feedback", 222: "HOME Safety (이력)",
    229: "HOME Progress", 230: "INIT Scan (이력)", 232: "Position Tracking",
}
SERVO_IDS = list(range(11, 18))
STATUS_FIELDS = (
    "state", "motion_state", "operation", "operation_status", "feedback_valid",
    "torque_off_verified", "initialization_complete", "calibration_valid",
    "move_allowed", "home_phase", "application_ready", "application_ready_reason", "calibration_bypass_active",
)


def _pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate JSON key: {key}")
        result[key] = value
    return result


def _constant(value: str) -> None:
    raise ValueError(f"Non-finite JSON number: {value}")


def load_json(text: str) -> Any:
    try:
        return json.loads(text, object_pairs_hook=_pairs, parse_constant=_constant)
    except (RecursionError, json.JSONDecodeError) as exc:
        raise ValueError(f"Invalid JSON: {exc}") from exc


def encode_command(text: str, *, register_access: bool = False,
                   allow_write: bool = False) -> tuple[int, bytes]:
    """Canonical JSON framing. Raw writes are an explicit GUI operator path.

    Firmware remains the final authority for target, state and torque admission.
    The SerialWorker still permits only one outstanding UART request.
    """
    if len(text.encode("utf-8")) > 512:
        raise ValueError("명령은 512 bytes 이하여야 합니다")
    data = load_json(text)
    if not isinstance(data, dict) or type(data.get('T')) is not int:
        raise ValueError('JSON object with integer T required')
    command = data['T']
    if command < 0 or command > 65535:
        raise ValueError('T must be an unsigned 16-bit integer')
    if allow_write:
        return command, (json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n").encode()
    if command not in (*COMMANDS, 233, 240, 241):
        raise ValueError("읽기 요청 이외는 명시적 raw write 경로로만 허용합니다")
    if command == 233:
        if not register_access:
            raise ValueError('T233은 Servo Feedback의 Register Read에서만 사용하세요')
        if set(data) - {'T', 'id'} or ('id' in data and (type(data['id']) is not int or data['id'] not in SERVO_IDS)):
            raise ValueError('T233 invalid fields/Servo ID')
        return command, (json.dumps(data, separators=(",", ":")) + "\n").encode()
    allowed = {'T', 'seq', 'record_type', 'run'} if command == 232 else {'T'}
    if set(data) - allowed:
        raise ValueError('허용되지 않은 추가 필드; T232에만 seq 허용')
    if 'seq' in data and (type(data['seq']) is not int or not 0 <= data['seq'] <= 0xffffffff):
        raise ValueError('seq는 0..4294967295 정수여야 합니다')
    if 'run' in data and (type(data['run']) is not int or not 0 <= data['run'] <= 0xffffffff):
        raise ValueError('invalid run')
    if 'record_type' in data and data['record_type'] not in ('detailed', 'long_term'):
        raise ValueError('invalid record_type')
    return command, (json.dumps(data, separators=(",", ":")) + "\n").encode()


def is_read_query(text: str) -> bool:
    """Strict schema classification, never a permissive field-subset heuristic."""
    try:
        command, wire = encode_command(text, register_access=True)
    except ValueError:
        return False
    return command != 233 or 'id' not in load_json(wire.decode())


@dataclass(frozen=True)
class RawRequest:
    text: str

    def encode(self) -> tuple[int, bytes]:
        return encode_command(self.text, allow_write=True)


@dataclass(frozen=True)
class LineEvent:
    kind: str
    text: str
    data: dict[str, Any] | None = None


class LineDecoder:
    """Byte framing preserves split UTF-8; overlong lines are discarded to EOL."""
    def __init__(self, max_line: int = 16384) -> None:
        self.max_line = max_line
        self.buffer = bytearray()
        self.discarding = False

    def reset(self) -> None:
        self.buffer.clear()
        self.discarding = False

    def feed(self, chunk: bytes) -> list[LineEvent]:
        events = []
        for byte in chunk:
            if byte in (10, 13):
                if self.buffer:
                    raw = bytes(self.buffer)
                    self.buffer.clear()
                    try:
                        line = raw.decode("utf-8").strip()
                    except UnicodeDecodeError:
                        events.append(LineEvent("error", "Invalid UTF-8: " + repr(raw)))
                        continue
                    if not line:
                        continue
                    try:
                        data = load_json(line)
                    except ValueError:
                        kind = "error" if line.startswith(("{", "[")) else "log"
                        events.append(LineEvent(kind, line))
                    else:
                        if isinstance(data, dict):
                            events.append(LineEvent("json", line, data))
                        else:
                            events.append(LineEvent("error", "JSON object required: " + line))
                self.discarding = False
            elif not self.discarding:
                self.buffer.append(byte)
                if len(self.buffer) > self.max_line:
                    events.append(LineEvent("error", "RX line too long; discarded until CR/LF"))
                    self.buffer.clear()
                    self.discarding = True
        return events


# Required fields match printf replies in main/main.cpp. Extra future fields
# are retained in the details view but cannot change outbound command policy.
STRINGS = {
    211: "state motion_state operation operation_status home_id13_last_verified home_phase control_mode",
    219: "initialization_status", 229: "state operation operation_status fault_hold_status",
}
BOOLS = {
    211: "feedback_valid torque_write_enabled pwm_output_enabled position_output_enabled physical_servo_enabled torque_off_verified initialization_complete calibration_valid move_allowed vendor_park_enabled",
    219: "initialization_complete calibration_valid move_allowed execution_enabled",
    220: "calibration_valid record_verified persisted",
    221: "ok",
    222: "development_mode joint_limits_verified fault_hold_output_enabled fault_hold_bench_enabled home_execution_enabled full_home_execution_enabled home_safe_fault_hold_enabled fault_recorded feedback_fresh_at_fault id13_last_verified_off_at_fault",
    229: "home_target_valid", 230: "scan_verified torque_state_current",
}
INTS = {
    211: "home_phase_code", 220: "schema_version", 221: "oldest_age_us",
    222: "fault_home_phase_code fault_id13_last_verified_code",
    229: "home_phase_code home_stage", 230: "torque_on_mask mode_mismatch_mask",
}


def home_phase(code: int, stage: int) -> str:
    phases = ["NOT_STARTED", "PREPARE", "MOVE_BASE", "RELEASE_SHOULDER",
              "MOVE_SHOULDER", "SETTLE_SHOULDER", "SET_SHOULDER_GOAL",
              "VERIFY_SHOULDER_GOAL", "VERIFY_SHOULDER_POSITION", "RESTORE_SHOULDER"]
    if 0 <= code < len(phases):
        return phases[code]
    if code == 10:
        return ["MOVE_ELBOW", "MOVE_WRIST", "MOVE_ROLL", "MOVE_GRIPPER"][stage] if 0 <= stage < 4 else "MOVE_REST_UNKNOWN"
    return "COMPLETED" if code == 11 else "UNKNOWN"


def validate_response(data: dict[str, Any]) -> dict[str, Any]:
    command = data.get("T")
    if type(command) is not int or command not in (*COMMANDS, 233, 240, 241):
        raise ValueError("Unknown/missing response T")
    # Backward-compatible read-only display; missing readiness never authorizes MOVE.
    for key in ('application_ready', 'calibration_bypass_active', 'mechanical_reference_verified', 'mapper_compatible', 'registration_enabled'):
        if key in data and type(data[key]) is not bool:
            raise ValueError(f'invalid {key}')
    for key in ('application_ready_reason', 'calibration_reason'):
        if key in data and type(data[key]) is not str:
            raise ValueError(f'invalid {key}')
    if command in (240,241):
        return validate_position_response(data)
    if command == 233:
        return validate_registers(data)
    if command == 232:
        return validate_tracking(data)
    if data.get("ok") is False:
        if not isinstance(data.get("error", data.get("status")), str):
            raise ValueError("Error response missing reason")
        return data
    for schema, expected in ((STRINGS, str), (BOOLS, bool), (INTS, int)):
        for key in schema.get(command, "").split():
            if type(data.get(key)) is not expected:
                raise ValueError(f"T{command}: invalid/missing {key}")
    if command in (221, 230) and (
        data.get("servo_ids") != SERVO_IDS or
        any(type(i) is not int for i in data["servo_ids"])
    ):
        raise ValueError("Expected servo_ids 11..17")
    arrays = {220: ("zero_raw", "direction", "raw_limits"),
              221: ("positions", "velocities"), 229: ("home_targets",)}
    for key in arrays.get(command, ()):
        values = data.get(key)
        if not isinstance(values, list) or len(values) != 7:
            raise ValueError(f"{key}: expected seven values")
        if command != 220 and any(type(v) is not int for v in values):
            raise ValueError(f"{key}: expected raw integers")
    if command == 221 and data["oldest_age_us"] < 0:
        raise ValueError("oldest_age_us must be nonnegative")
    return data


class RequestGate:
    """One in-flight request, with monotonic timeout. Timeout ends the session."""
    def __init__(self, timeout: float = 2.0) -> None:
        self.timeout = timeout
        self.connected = False
        self.pending: int | None = None
        self.started = 0.0

    def connect(self) -> None:
        self.connected = True
        self.pending = None

    def disconnect(self) -> int | None:
        pending = self.pending
        self.connected = False
        self.pending = None
        return pending

    def begin(self, command: int, now: float) -> None:
        if not self.connected or self.pending is not None:
            raise ValueError("Disconnected or request already pending")
        if command not in (*COMMANDS, 233, 240, 241):
            raise ValueError("Command blocked")
        self.pending, self.started = command, now

    def receive(self, data: dict[str, Any], now: float) -> str | None:
        if self.pending is None:
            return None
        # Untagged firmware errors cannot prove correlation. End session.
        if "T" not in data and data.get("ok") is False:
            self.disconnect()
            return "uncorrelated_error"
        if type(data.get("T")) is not int or data["T"] != self.pending:
            return None
        latency = (now - self.started) * 1000
        self.pending = None
        if data.get('T') == 232 and data.get('ok') is False and data.get('sample', 'missing') is None:
            return f"T232 기록 없음/seq 유실 ({latency:.0f} ms); 모터 오류 판정 아님"
        if data.get("ok") is False:
            return f"Firmware error ({latency:.0f} ms): {data.get('error', data.get('status'))}"
        return f"조회 응답 수신 ({latency:.0f} ms); 동작 완료 판정 아님"

    def begin_raw(self, command: int, now: float) -> None:
        if not self.connected or self.pending is not None or not 0 <= command <= 65535:
            raise ValueError('Raw command blocked or request pending')
        self.pending, self.started = command, now

    def begin_action(self, command: int, now: float) -> None:
        if not self.connected or self.pending is not None or command not in (102, 210, 215, 217, 231):
            raise ValueError("Action blocked or request already pending")
        self.pending, self.started = command, now

    def expired(self, now: float) -> int | None:
        if self.pending is not None and now - self.started >= self.timeout:
            return self.disconnect()
        return None
