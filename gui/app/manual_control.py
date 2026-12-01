"""Pure state machine for explicitly approved manual operations; no serial I/O."""
from dataclasses import dataclass
from datetime import datetime
import json
import math
from typing import Any
from app.protocol import validate_response


@dataclass(frozen=True)
class Action:
    label: str
    t: int
    cmd: int
    states: tuple[str, ...]
    warning: str
    timeout: float = 60.0


ACTIONS = {
    "on": Action("Servo ON", 210, 1, ("DISARMED",), "토크 ON 및 현재 위치 HOLD를 요청합니다. 주변과 지지 상태를 확인하세요."),
    "park": Action("Parking", 210, 0, ("ARMED",), "로봇팔이 PARK 위치로 이동한 뒤 토크를 해제합니다. 이동 공간과 지지 상태를 확인하세요."),
    "base": Action("Home BASE_ONLY", 217, 1, ("ARMED",), "BASE가 움직입니다. HOME 실행을 명시적으로 승인하세요.", 540.0),
    "full": Action("Home FULL", 217, 2, ("ARMED",), "전체 HOME 동작 및 Shoulder 토크 전환이 발생합니다. Parking 이력은 실제 PARK 위치를 보증하지 않습니다. 물리 위치는 펌웨어가 최종 검사합니다.", 540.0),
    "off": Action("Servo OFF (No Park)", 215, 0, ("ARMED", "ARMING", "BOOT_RECOVERY"), "위험: 중력 낙하 위험! Parking 없이 토크를 해제합니다. 로봇팔을 기계적으로 지지한 상태에서만 승인하세요. E-stop이 아닙니다."),
    "recover": Action("ERROR Recovery", 231, 1, ("ERROR",), "INIT 진단 재검사만 요청하며 Torque를 변경하지 않습니다. BOOT_RECOVERY는 안전한 DISARMED나 Servo OFF 완료가 아닙니다."),
}
FRESH_SECONDS = 2.0  # display/button cache lifetime
AUTHORIZATION_SECONDS = 1.0  # final write authorization remains stricter


@dataclass(frozen=True)
class ApprovedAction:
    """Internal typed envelope. Raw JSON submission cannot create this route."""
    name: str
    expires_at: float

    def encode(self, now: float) -> tuple[int, bytes]:
        if self.name not in ACTIONS or not math.isfinite(self.expires_at) or now >= self.expires_at:
            raise ValueError("Action authorization expired/invalid; repeat confirmation")
        action = ACTIONS[self.name]
        return action.t, (json.dumps({"T": action.t, "cmd": action.cmd}, separators=(",", ":")) + "\n").encode()


def parse_ack(data: dict[str, Any], command: int) -> bool:
    """Only the exact firmware ACK shapes. Invalid ACK must end the session."""
    keys = {"T", "ok", "status"} if command == 231 else {"ok", "status"}
    if set(data) != keys or type(data.get("ok")) is not bool:
        raise ValueError("Unexpected action ACK shape")
    if command == 231 and (type(data["T"]) is not int or data["T"] != 231):
        raise ValueError("Wrong action ACK T")
    if data["ok"] is True and data["status"] == "accepted":
        return True
    if data["ok"] is False and data["status"] in (
        "motor_unavailable", "invalid_command", "invalid_json", "invalid_target", "unsupported_command"
    ):
        return False
    raise ValueError("Invalid action ACK status")


class ManualController:
    def __init__(self) -> None:
        self.connected = False
        self.phase = "IDLE"
        self.name: str | None = None
        self.last_name: str | None = None
        self.requires_reconcile = False
        self.sync_phase = "IDLE"
        self.sync_sample: dict[str, Any] = {}
        self.sync_after = 0.0
        self.sync_message = ""
        self.ack_at: float | None = None
        self.home_at: float | None = None
        self.progress_at = 0.0
        self.status: dict[str, Any] = {}
        self.status_at: float | None = None
        self.status_stamp = "—"
        self.started = 0.0
        self.started_stamp = "—"
        self.ended: float | None = None
        self.deadline: float | None = None
        self.result = "IDLE"
        self.message = "동작 명령은 승인 전후 T211 확인 후 전송합니다."
        self.park_verified = False
        self.progress_seen = False
        self.baseline: dict[str, Any] = {}
        self.home: dict[str, Any] = {}
        self.next_poll = {211: 0.0, 229: 0.0}

    @property
    def active(self) -> bool:
        return self.phase not in ("IDLE", "DONE")

    def finish(self, result: str, message: str, now: float) -> None:
        self.phase, self.result, self.message, self.ended = "DONE", result, message, now
        self.last_name, self.name = self.name or self.last_name, None
        self.deadline = None
        self.next_poll = {}
        self.baseline = {}
        self.ack_at = None
        self.progress_seen = False
        self.progress_at = 0.0
        if result == "UNKNOWN":
            self.requires_reconcile = True
            self.sync_message = "UNKNOWN: Refresh / Reconcile Status 필요 (정지 보장 없음)"
        if result in ("UNKNOWN", "FAILED"):
            self.park_verified = False

    def connection(self, connected: bool, now: float) -> None:
        if self.active:
            self.finish("UNKNOWN", "연결 해제: 물리적 정지/Servo OFF 확인 불가", now)
        self.sync_phase = "IDLE"
        self.sync_sample = {}
        self.connected = connected
        self.status, self.status_at = {}, None
        self.status_stamp = "—"
        self.park_verified = False

    def fresh(self, now: float) -> bool:
        return self.connected and self.status_at is not None and 0 <= now - self.status_at <= FRESH_SECONDS

    def allowed(self, name: str, now: float) -> str | None:
        if self.requires_reconcile:
            return "Refresh / Reconcile Status로 현재 상태 확인 필요"
        if not self.fresh(now):
            return "최신 T211이 필요합니다"
        if self.status.get("state") not in ACTIONS[name].states:
            return f"허용 상태: {' / '.join(ACTIONS[name].states)}"
        if name == "full" and not self.park_verified:
            return "이번 연결에서 GUI가 확인한 Parking 성공 이력이 필요합니다"
        if name != "recover" and self.status.get("control_mode") != "POSITION":
            return "POSITION firmware만 지원합니다"
        if name != "recover" and self.status.get("torque_write_enabled") is not True:
            return "Firmware torque_write_enabled=false"
        if name == "park" and self.status.get("vendor_park_enabled") is not True:
            return "Firmware vendor_park_enabled=false"
        return None

    def start(self, name: str, now: float) -> None:
        if name not in ACTIONS:
            raise ValueError("Invalid action")
        if not self.connected:
            raise ValueError("Connection lost")
        if self.active:
            raise ValueError("Another manual operation active")
        if self.requires_reconcile:
            raise ValueError("UNKNOWN: Refresh / Reconcile Status 필요")
        if self.sync_phase != "IDLE":
            raise ValueError("Status reconciliation active")
        self.name, self.phase, self.result = name, "PREFLIGHT", "PENDING"
        self.started, self.ended = now, None
        self.started_stamp = datetime.now().astimezone().isoformat(timespec="seconds")
        self.deadline = now + ACTIONS[name].timeout
        self.progress_seen = False
        self.progress_at = 0.0
        self.ack_at = None
        self.home_at = None
        self.home = {}
        self.message = "승인 전 최신 T211 조회 대기"

    def confirm(self, approved: bool, now: float) -> None:
        if self.phase != "CONFIRM":
            return
        if not approved:
            self.finish("CANCELLED", "사용자가 취소했습니다. 동작 명령 미전송", now)
        else:
            self.phase = "RECHECK"
            self.message = "승인 후 T211 재조회 대기"

    def check_timeout(self, now: float) -> bool:
        if self.active and self.deadline is not None and now >= self.deadline:
            self.finish("UNKNOWN", "작업 전체 Timeout: 완료/정지/토크 OFF 확인 불가. 자동 재전송 없음", now)
            return True
        return False

    def request(self, now: float) -> int | ApprovedAction | None:
        if not self.connected or self.check_timeout(now):
            return None
        if self.sync_phase == "REQUEST" and now >= self.sync_after:
            self.sync_phase = "WAIT"
            return 211
        if self.phase in ("PREFLIGHT", "RECHECK"):
            self.phase = "WAIT_" + self.phase
            return 211
        if self.phase == "READY":
            reason = self.allowed(self.name, now)
            if self.status_at is None or not 0 <= now - self.status_at < AUTHORIZATION_SECONDS:
                reason = "전송 승인용 T211 만료; 승인 전후 재조회 필요"
            if reason:
                self.finish("FAILED", "전송 차단: " + reason, now)
                return None
            self.phase = "ACK"
            self.message = "동작 명령 전송 예약 / 실제 write 및 ACK 대기 (완료 아님)"
            if self.name not in ("on",):
                self.park_verified = False  # consume history for motion/off/recovery
            return ApprovedAction(self.name, min(self.deadline, self.status_at + AUTHORIZATION_SECONDS))
        if self.phase == "RUNNING":
            commands = [211, 229] if self.name in ("base", "full") else [211]
            command = min(commands, key=lambda t: self.next_poll[t])
            if now >= self.next_poll[command]:
                self.next_poll[command] = now + (0.5 if command == 211 else 1.0)
                return command
        return None

    def ack(self, data: dict[str, Any], now: float) -> None:
        if self.check_timeout(now):
            return
        if self.phase != "ACK":
            self.finish("UNKNOWN", "Unexpected/late ACK", now)
            return
        try:
            accepted = parse_ack(data, ACTIONS[self.name].t)
        except ValueError as exc:
            self.finish("UNKNOWN", str(exc), now)
            return
        if not accepted:
            self.finish("FAILED", "Firmware rejected: " + data["status"], now)
            return
        self.ack_at = now
        self.phase = "RUNNING"
        self.message = "ACK accepted — FSM 완료 대기; 물리 동작 완료 아님"
        self.next_poll = {211: now, 229: now}

    def response(self, data: dict[str, Any], now: float) -> None:
        validate_response(data)
        # Snapshot ownership is independent of operation lifecycle: even the
        # response which discovers a timeout must refresh/invalidate the cache.
        if data.get("T") == 211:
            if data.get("ok") is False:
                self.status, self.status_at = {}, None
                self.status_stamp = "—"
            else:
                self.status, self.status_at = dict(data), now
                self.status_stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
                if data["state"] in ("ERROR", "INIT", "BOOT_RECOVERY", "HOMING", "PARKING", "FAULT_HOLD"):
                    self.park_verified = False
        if self.check_timeout(now):
            return
        if data.get("T") == 229:
            self.home, self.home_at = dict(data), now
            if self.phase == "RUNNING" and self.name in ("base", "full") and self.ack_at is not None and now >= self.ack_at:
                if data.get("state") == "HOMING" and data.get("operation") == "HOME" and data.get("operation_status") == "RUNNING":
                    self.progress_seen, self.progress_at = True, now
                if data.get("state") == "ERROR" or data.get("operation_status") == "FAILED":
                    self.finish("FAILED", "T229 HOME failure; 토크 OFF 보장 없음", now)
                else:
                    self._home_completion(now)
            return
        if data.get("T") != 211:
            return
        if data.get("ok") is False:
            self.sync_phase = "IDLE"
            self.sync_message = "T211 조회 실패; 동기화하지 않음"
            if self.active:
                self.finish("UNKNOWN", "T211 조회 실패", now)
            return
        if self.sync_phase == "WAIT":
            self._sync_response(data, now)
        if self.phase in ("WAIT_PREFLIGHT", "WAIT_RECHECK"):
            reason = self.allowed(self.name, now)
            if reason:
                self.finish("FAILED", "전송 차단: " + reason, now)
            elif self.phase == "WAIT_PREFLIGHT":
                self.baseline = dict(data)
                self.phase = "CONFIRM"
            elif any(data[k] != self.baseline[k] for k in ("state", "operation", "operation_status")):
                self.finish("FAILED", "승인 중 상태 변경: 다시 확인해야 합니다. 동작 미전송", now)
            else:
                self.baseline = dict(data)
                self.phase = "READY"
            return
        if self.phase != "RUNNING" or self.ack_at is None or now < self.ack_at:
            return
        state, op, status = data["state"], data["operation"], data["operation_status"]
        if self.name == "recover":
            # Latched HOME/PARK FAILED belongs to the previous operation; rescan does not reset it.
            if state == "INIT":
                self.progress_seen = True
            elif state in ("DISARMED", "BOOT_RECOVERY"):
                self.finish("COMPLETED", "복구 경로 확인: " + state +
                            (" — Servo OFF 완료 아님, 토크가 남아 있을 수 있음" if state == "BOOT_RECOVERY" else " — INIT 재검사 경로 종료"), now)
            elif state == "ERROR":
                self.finish("FAILED", "Recovery 후 ERROR (재검사 거부/실패 또는 미진행)", now)
            return
        # Ignore an unchanged historical FAILED until a new operation has progressed.
        new_failure = status == "FAILED" and (self.progress_seen or
            (op, status) != (self.baseline.get("operation"), self.baseline.get("operation_status")))
        if state in ("ERROR", "FAULT_HOLD") or new_failure:
            self.finish("FAILED", f"FSM failure: {state} / {op} / {status}; 토크 OFF 보장 없음", now)
            return
        if self.name == "on" and state == "ARMED":
            self.finish("COMPLETED", "T211 state=ARMED 확인", now)
        elif self.name == "off" and state == "DISARMED" and data["torque_off_verified"]:
            self.finish("COMPLETED", "DISARMED / torque_off_verified=true 확인", now)
        elif self.name in ("park", "base", "full"):
            expected = "PARK" if self.name == "park" else "HOME"
            if op == expected and status == "RUNNING" and state == ("PARKING" if self.name == "park" else "HOMING"):
                self.progress_seen, self.progress_at = True, now
            if self.progress_seen and op == expected and status == "INTERRUPTED":
                self.finish("FAILED", "Operation INTERRUPTED; 토크 OFF 보장 없음", now)
            completed = op == expected and status == "COMPLETED" and (
                self.progress_seen or self.baseline.get("state") != "DISARMED")
            if self.name == "park" and completed and state == "DISARMED" and data["torque_off_verified"]:
                self.park_verified = True
                self.finish("COMPLETED", "Parking 완료 / torque_off_verified=true 확인", now)
            elif self.name in ("base", "full"):
                self._home_completion(now)

    @staticmethod
    def _home_done(data: dict[str, Any], command: int) -> bool:
        phase = data.get("home_phase") == "COMPLETED" if command == 211 else data.get("home_phase_code") == 11
        return data.get("state") == "ARMED" and data.get("operation") == "HOME" and data.get("operation_status") == "COMPLETED" and phase

    def _home_completion(self, now: float) -> None:
        if self.phase != "RUNNING" or self.name not in ("base", "full") or self.ack_at is None:
            return
        if self.status_at is None or self.status_at < self.ack_at or not self._home_done(self.status, 211):
            return
        if self.progress_seen:
            # A newer RUNNING must never combine with an older COMPLETED snapshot.
            if self.status_at >= self.progress_at:
                self.finish("COMPLETED", "HOME 완료 / ARMED (토크 ON 상태); 새 진행 관측", now)
            return
        # Fast HOME: baseline differs AND two independently requested post-ACK views agree.
        paired = self.home_at is not None and self.home_at >= self.ack_at and abs(self.home_at - self.status_at) <= 1.0 and self._home_done(self.home, 229)
        if not paired:
            return
        if not self._home_done(self.baseline, 211):
            self.finish("COMPLETED", "HOME 완료: 승인 후 baseline 변화 + ACK 이후 T211/T229 일치 (RUNNING 미관측)", now)
        elif now - self.ack_at >= 2.0:
            self.finish("UNKNOWN", "과거 HOME 완료와 구별할 새 진행 증거 없음; 상태 재동기화 필요", now)

    def reconcile(self, now: float) -> None:
        if not self.connected or self.active or self.sync_phase != "IDLE":
            raise ValueError("연결/작업/현재 조회 완료 후 재동기화하세요")
        self.sync_phase, self.sync_after = "REQUEST", now
        self.sync_sample = {}
        self.sync_message = "새 T211 두 번으로 현재 상태 동기화 중; 과거 작업 결과는 변경하지 않음"

    def _sync_response(self, data: dict[str, Any], now: float) -> None:
        stable = data["state"] in ("ARMED", "DISARMED", "ERROR", "BOOT_RECOVERY") and data["operation_status"] != "RUNNING"
        if data["state"] == "DISARMED":
            stable = stable and data["torque_off_verified"] is True
        if data["state"] == "ARMED":
            stable = stable and data["feedback_valid"] is True
        keys = ("state", "operation", "operation_status", "torque_off_verified", "feedback_valid")
        if not stable:
            self.sync_phase = "IDLE"
            self.requires_reconcile = True
            self.sync_message = "동작 진행/불확실 상태: 제어 잠금 유지. 읽기 조회 후 다시 동기화하세요"
        elif not self.sync_sample:
            self.sync_sample = dict(data)
            self.sync_after, self.sync_phase = now + 0.5, "REQUEST"
        elif all(data[k] == self.sync_sample[k] for k in keys):
            self.requires_reconcile, self.sync_phase = False, "IDLE"
            self.sync_sample = {}
            self.sync_message = "현재 상태 동기화 확인. 과거 UNKNOWN은 유지; 명령별 승인/재검사 필요"
        else:
            self.sync_phase = "IDLE"
            self.requires_reconcile = True
            self.sync_message = "조회 사이 상태 변경: 제어 잠금 유지, 다시 동기화하세요"
