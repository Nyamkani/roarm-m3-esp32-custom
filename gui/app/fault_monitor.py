"""Read-only fault history. Never authorizes motion or infers motor stop."""
from collections import deque
from copy import deepcopy
import re
from typing import Any
from app.diagnostics import stamp
from app.manual_control import ManualController


class FaultMonitor:
    def __init__(self) -> None:
        self.events: deque[dict[str, Any]] = deque(maxlen=200)
        self.connected = False
        self.status: dict[str, Any] = {}
        self.previous_normal: dict[str, Any] = {}
        self.home: dict[str, Any] = {}
        self.snapshot: dict[str, Any] | None = None
        self.last_error = '—'
        self.first_at = '—'
        self.last_at = '—'
        self.signature = None
        self.terminal_seen = None

    def record(self, kind: str, detail: Any) -> None:
        now = stamp()
        if self.first_at == '—':
            self.first_at = now
        self.last_at = now
        self.events.append({'time': now, 'type': kind, 'detail': deepcopy(detail)})

    def connection(self, connected: bool) -> None:
        if self.connected and not connected:
            self.record('DISCONNECTED', 'Stop/torque OFF not verified')
        self.connected = connected
        if not connected:
            self.status = {}
            self.signature = None

    def response(self, data: dict[str, Any]) -> bool:
        """True on a new FSM fault/failed operation, never on T221 failure."""
        if data.get('T') == 229:
            self.home = deepcopy(data)
        if data.get('T') == 221 and data.get('error') == 'raw_feedback_unavailable':
            self.record('RAW_FEEDBACK_UNAVAILABLE', data)
        if data.get('T') != 211 or data.get('ok') is False:
            return False
        self.status = deepcopy(data)
        signature = (data['state'], data['operation'], data['operation_status'])
        changed = signature != self.signature
        self.signature = signature
        fault = data['state'] in ('ERROR', 'FAULT_HOLD')
        failed = data['operation'] in ('HOME', 'PARK') and data['operation_status'] == 'FAILED'
        if not fault and not failed:
            self.previous_normal = deepcopy(data)
        if not changed:
            return False  # latched FAILED is not a new event on every poll
        if fault:
            self.record('FSM_ERROR' if data['state'] == 'ERROR' else 'FAULT_HOLD', data)
        if failed:
            self.record(data['operation']+'_FAILED', data)
        return fault or failed

    def terminal(self, control: ManualController) -> None:
        key = (control.started, control.ended, control.result)
        if control.ended is None or key == self.terminal_seen:
            return
        self.terminal_seen = key
        if control.result == 'FAILED' and ('전송 차단' in control.message or '승인 중 상태 변경' in control.message):
            self.record('COMMAND_REJECTED', control.message)

    def log(self, kind: str, message: str) -> None:
        plain = re.sub(r'\x1b\[[0-9;]*m', '', message)
        if kind == 'ESP-IDF' and (re.search(r'(^|\s)E\s*\(', plain) or 'ERROR' in plain):
            self.last_error = message
            self.record('ESP_IDF_ERROR', message)
