"""Bounded, read-only post-operation collection; never decides motor outcome."""
from collections import deque
from copy import deepcopy
from datetime import datetime
import re
from typing import Any
from app.manual_control import ManualController


def stamp() -> str:
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


class Diagnostics:
    def __init__(self) -> None:
        self.seen = None
        self.pending: list[int] = []
        self.waiting: int | None = None
        self.report: dict[str, Any] = {}
        self.errors: deque[dict[str, str]] = deque(maxlen=50)
        self.snapshot: dict[str, Any] | None = None

    def log(self, kind: str, text: str) -> None:
        plain = re.sub(r'\x1b\[[0-9;]*m', '', text)
        if kind == 'ESP-IDF' and (re.search(r'(^|\s)E\s*\(', plain) or 'ERROR' in plain):
            self.errors.append({'received_at': stamp(), 'text': text})

    def observe(self, control: ManualController, now: float) -> bool:
        key = (control.started, control.ended, control.result)
        if control.active or control.ended is None or not control.last_name or key == self.seen:
            return False
        self.seen = key
        # Never abandon a request already owned by the UART. Only bounded future reads.
        self.pending = [211] if control.connected else []
        if control.result != 'FAILED' or control.last_name not in ('base', 'full', 'park'):
            return False
        self.capture(control, now, 'operation FAILED')
        return True

    def capture(self, control: ManualController, now: float, reason: str) -> None:
        self.report = {'failure_received_at': stamp(), 'trigger': reason, 'action': control.last_name,
                       'result': control.result, 'message': control.message,
                       'T211_at_failure': deepcopy(control.status),
                       'T229_last_observed': deepcopy(control.home),
                       'T211_received_monotonic': control.status_at, 'T229_received_monotonic': control.home_at,
                       'last_successful_T221': deepcopy(self.snapshot),
                       'esp_idf_errors_recent': list(self.errors),
                       'note': 'ERROR phase/fault may be historical. Non-atomic readbacks; no causal inference.',
                       'readbacks': {}, 'collection': 'PENDING' if control.connected else 'INCOMPLETE: disconnected'}
        if self.snapshot is not None:
            self.report['snapshot_age_at_failure_us'] = self.snapshot['data']['oldest_age_us'] + max(0, now-self.snapshot['monotonic'])*1e6
        if control.connected:
            self.pending = [211, 222, 229]

    def request(self) -> int | None:
        if self.waiting is not None or not self.pending:
            return None
        self.waiting = self.pending.pop(0)
        return self.waiting

    def response(self, data: dict[str, Any]) -> bool:
        if data.get('T') != self.waiting:
            return False
        self.waiting = None
        if not self.report or self.report.get('collection') != 'PENDING':
            return False
        self.report['readbacks'][str(data['T'])] = {'received_at': stamp(), 'data': deepcopy(data)}
        if not self.pending:
            self.report['collection'] = 'COLLECTED (readbacks may contain firmware errors)'
            self.report['esp_idf_errors_recent'] = list(self.errors)
        return True

    def disconnect(self) -> None:
        if self.report.get('collection') == 'PENDING':
            self.report['collection'] = 'INCOMPLETE: connection lost; no retry'
        self.pending.clear()
        self.waiting = None
        self.snapshot = None
        self.errors.clear()
