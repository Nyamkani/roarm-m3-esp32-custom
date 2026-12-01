"""T232 schema, bounded capture and sequential read-only download (no Qt/UART)."""
import csv
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

INTEGER_FIELDS = ('seq timestamp_us operation phase stage servo_id final_goal commanded_goal '
                  'last_tx_goal tx_status tx_timestamp_us present_position present_velocity '
                  'present_current feedback_timestamp_us feedback_age_us target_error '
                  'tracking_error stable_count comm_state reason').split()
BOOLEAN_FIELDS = 'command_valid tx_valid feedback_valid terminal'.split()
CSV_FIELDS = ['event_flags', 'record_type', 'capture_status', 'truncated', 'overwritten', 'dropped', 'missing_before', 'start_us', 'end_us', 'terminal_reason', 'sample_interval_us', 'session', 'run', 'received_utc', 'capture_frozen', 'download_status',
              *INTEGER_FIELDS, *BOOLEAN_FIELDS, 'servo_goal_readback']
REASONS = ['NONE', 'TIMEOUT', 'TX_FAILED', 'ERROR_TRANSITION', 'FAULT_HOLD',
           'OPERATOR_ABORT', 'TRACKING_OR_LIMIT']


def validate_tracking(data: dict[str, Any]) -> dict[str, Any]:
    if type(data.get('ok')) is not bool:
        raise ValueError('T232: missing ok')
    if data['ok'] is False and isinstance(data.get('error'), str):
        return data
    for key in ('count', 'oldest_seq', 'newest_seq', 'run'):
        if type(data.get(key)) is not int or not 0 <= data[key] <= 0xffffffff:
            raise ValueError(f'T232: invalid {key}')
    if data.get('record_type', 'detailed') not in ('detailed', 'long_term'):
        raise ValueError('T232: invalid record_type')
    if 'record_type' in data:
        for key in ('recording', 'completed', 'truncated'):
            if type(data.get(key)) is not bool:
                raise ValueError(f'T232: invalid {key}')
        for key in ('start_us', 'end_us', 'terminal_reason', 'overwritten', 'dropped', 'evicted_run'):
            if type(data.get(key)) is not int or data[key] < 0:
                raise ValueError(f'T232: invalid {key}')
        if data.get('status') not in ('IDLE', 'RECORDING', 'COMPLETED', 'FAILED'):
            raise ValueError('T232: invalid lifecycle')
        if data['recording'] and (data['completed'] or data['frozen']):
            raise ValueError('T232: contradictory lifecycle')
    if data['count'] > (256 if data.get('record_type') == 'long_term' else 128) or type(data.get('frozen')) is not bool:
        raise ValueError('T232: invalid count/frozen')
    if data['count'] and (data['newest_seq'] - data['oldest_seq']) % 2**32 != data['count'] - 1:
        raise ValueError('T232: inconsistent sequence bounds')
    if not data['ok']:
        if 'sample' not in data or data['sample'] is not None:
            raise ValueError('T232: missing record must be null')
        return data
    s = data.get('sample')
    if not isinstance(s, dict) or not data['count']:
        raise ValueError('T232: missing sample')
    for key in INTEGER_FIELDS:
        if type(s.get(key)) is not int or not -(2**63) <= s[key] < 2**63:
            raise ValueError(f'T232: invalid {key}')
    for key in BOOLEAN_FIELDS:
        if type(s.get(key)) is not bool:
            raise ValueError(f'T232: invalid {key}')
    if 'servo_goal_readback' not in s or s['servo_goal_readback'] is not None:
        raise ValueError('T232: firmware does not provide servo goal readback')
    if not 0 <= s['seq'] <= 0xffffffff or (s['seq'] - data['oldest_seq']) % 2**32 >= data['count']:
        raise ValueError('T232: sample outside sequence bounds')
    if not 11 <= s['servo_id'] <= 17 or s['operation'] not in (1, 2):
        raise ValueError('T232: invalid servo/operation')
    if s['tx_status'] not in (0, 1, 2) or min(s['timestamp_us'], s['tx_timestamp_us'], s['feedback_timestamp_us']) < 0:
        raise ValueError('T232: invalid TX status/timestamp')
    if s['feedback_valid'] and s['feedback_age_us'] != s['timestamp_us'] - s['feedback_timestamp_us']:
        raise ValueError('T232: inconsistent feedback age')
    return data


def phase_label(s: dict[str, Any]) -> str:
    if s['operation'] == 2:
        phases = ['PREPARE', 'MOVE_BASE', 'RELEASE_SHOULDER', 'MOVE_SHOULDER',
                  'SETTLE_SHOULDER', 'SET_SHOULDER_GOAL', 'VERIFY_SHOULDER_GOAL',
                  'VERIFY_SHOULDER_POSITION', 'RESTORE_SHOULDER', 'MOVE_REST']
        if s['phase'] == 9 and 0 <= s['stage'] < 4:
            return ['MOVE_ELBOW', 'MOVE_WRIST', 'MOVE_ROLL', 'MOVE_GRIPPER'][s['stage']]
    else:
        phases = ['RELEASE_SHOULDER', 'MOVE', 'SET_SHOULDER_GOAL',
                  'VERIFY_SHOULDER_GOAL', 'VERIFY_SHOULDER_POSITION', 'RESTORE_SHOULDER']
    return phases[s['phase']] if 0 <= s['phase'] < len(phases) else 'UNKNOWN'


def plot_value(s: dict[str, Any], key: str) -> int | None:
    """Do not draw placeholders or stale feedback as measured current data."""
    feedback = s['feedback_valid'] and 0 <= s['feedback_age_us'] <= 30000
    if key in ('final_goal', 'commanded_goal') and not s['command_valid']:
        return None
    if key == 'final_goal' and s[key] < 0:
        return None
    if key == 'last_tx_goal' and not s['tx_valid']:
        return None
    if key.startswith('present_') and not feedback:
        return None
    if key in ('target_error', 'tracking_error') and not (feedback and s['command_valid'] and s['final_goal'] >= 0):
        return None
    return s[key]


class TrackingCapture:
    MAX_RECORDS = 2048

    def __init__(self) -> None:
        self.session = 0
        self.requested_run = 0
        self.record_type = 'detailed'
        self.view_type = 'detailed'
        self.remaining_types: list[str] = []
        self.archives: list[list[dict[str, Any]]] = []
        self.metas: dict[str, dict[str, Any]] = {}
        self.download_states: dict[tuple[int, int, str], str] = {}
        self.identity: tuple[int, int, int] | None = None
        self.records: dict[int | tuple[str, int], dict[str, Any]] = {}
        self.meta: dict[str, Any] = {}
        self.mode = 'IDLE'
        self.waiting: int | None = None
        self.next_due = 0.0
        self.cursor = 0
        self.bounds: tuple[int, int, int] | None = None
        self.done = 0
        self.message = 'WAITING — T232를 조회하세요. 현재 모터 상태가 아닌 저장 기록입니다.'
        self.download_status = 'NOT_DOWNLOADED'

    def connection(self, connected: bool) -> None:
        self.stop('새 연결 — 이전 기록은 새 응답까지 유지' if connected else 'DISCONNECTED — 로컬 기록 유지, 정지 확인 아님')
        if connected:
            self.session += 1

    def stop(self, message: str = '조회 중지 — 받은 기록 유지') -> None:
        if self.mode == 'DUMP' and self.bounds:
            self.download_states[(self.session, self.bounds[0], self.record_type)] = 'INCOMPLETE'
        if self.mode != 'IDLE' or message.startswith('INCOMPLETE'):
            self.download_status = 'INCOMPLETE'
        self.mode = 'IDLE'
        # Already transmitted reply must still be consumed, never cancelled on wire.
        self.waiting = None
        self.message = message

    def start(self, frozen: bool = False, record_type: str | None = None) -> None:
        if self.mode != 'IDLE' or self.waiting is not None:
            return
        if record_type is not None:
            self.view_type = record_type
            self.record_type = 'detailed' if record_type == 'merged' else record_type
            self.remaining_types = ['long_term'] if frozen and record_type == 'merged' else []
        self.mode = 'DISCOVER' if frozen else 'LATEST'
        self.message = '접수 — 기존 요청 및 Manual Control 종료 후 조회'
        self.bounds = None
        self.done = 0
        if frozen:
            self.download_status = 'PENDING'

    def request(self, now: float) -> dict[str, Any] | None:
        if self.mode == 'IDLE' or self.waiting is not None or now < self.next_due:
            return None
        request = {'T': 232, 'seq': self.cursor if self.mode == 'DUMP' else 0}
        if self.record_type != 'detailed' or 'record_type' in self.meta:
            request['record_type'] = self.record_type
        if self.requested_run:
            request['run'] = self.requested_run
        if self.bounds and 'record_type' in self.meta:
            request['run'] = self.bounds[0]
        return request

    def sent(self, seq: int, now: float) -> None:
        self.waiting = seq
        self.next_due = now + .5

    def response(self, data: dict[str, Any]) -> None:
        validate_tracking(data)
        expected, self.waiting = self.waiting, None
        if 'error' in data:
            self.stop('T232 오류: ' + data['error'])
            return
        if expected is not None and data['ok'] and expected != 0 and data['sample']['seq'] != expected:
            self.stop('INCOMPLETE — 요청 seq와 응답 불일치, 자동 재시도 없음')
            return
        if expected is not None and self.bounds and self.bounds[0] != data['run']:
            self.stop('INCOMPLETE — run mismatch')
            return
        if self.mode == 'DUMP' and self.bounds != (data['run'], data['oldest_seq'], data['newest_seq']):
            self.stop('INCOMPLETE — 다운로드 중 capture 변경; 재시도 없음')
            return
        if expected is not None and data.get('record_type', 'detailed') != self.record_type:
            self.stop('INCOMPLETE — record type mismatch')
            return
        if self.mode == 'DUMP' and not (data['frozen'] or data.get('completed') or data.get('status') == 'FAILED'):
            self.stop('INCOMPLETE — frozen 해제; 다운로드 중지')
            return
        self.meta = {k: v for k, v in data.items() if k != 'sample'}
        record_type = data.get('record_type', 'detailed')
        if self.identity and self.identity[:2] != (self.session, data['run']):
            self.archive_current()
            self.identity = None
            self.download_status = 'PENDING' if self.mode == 'DISCOVER' else 'NOT_DOWNLOADED'
        self.metas[record_type] = self.meta
        if data['ok']:
            s = deepcopy(data['sample'])
            identity = (self.session, data['run'], s['servo_id'])
            if self.identity != identity:
                if self.identity is not None:
                    self.archive_current()  # Never connect curves across boot/run/servo.
                self.identity = identity
                if self.mode != 'DISCOVER':
                    self.download_status = 'NOT_DOWNLOADED'
            key = s['seq'] if record_type == 'detailed' else ('long_term', s['seq'])
            existing = self.records.get(key)
            if existing and any(existing[k] != s[k] for k in INTEGER_FIELDS + BOOLEAN_FIELDS):
                self.stop('INCOMPLETE — 동일 seq 내용 변경 (재부팅 가능), 연결을 다시 확인하세요')
                return
            if not existing:
                s.update(session=self.session, run=data['run'], capture_frozen=data['frozen'],
                         received_utc=datetime.now(timezone.utc).isoformat(),
                         record_type=record_type, capture_status=data.get('status', 'FAILED' if data['frozen'] else 'RECORDING'),
                         truncated=data.get('truncated', False), overwritten=data.get('overwritten', 0),
                         dropped=data.get('dropped', 0), start_us=data.get('start_us', 0), end_us=data.get('end_us', 0),
                         terminal_reason=data.get('terminal_reason', 0),
                         sample_interval_us=3000000 if record_type == 'long_term' else 20000)
                self.records[key] = s
                if len(self.records) > self.MAX_RECORDS:
                    del self.records[min(self.records, key=lambda seq: self.records[seq]['timestamp_us'])]
            else:
                for field in ('truncated', 'overwritten', 'dropped', 'start_us', 'end_us', 'terminal_reason'):
                    existing[field] = data.get(field, existing.get(field))
                existing['capture_status'] = data.get('status', existing.get('capture_status'))
                existing['capture_frozen'] = data['frozen']
                existing['received_utc'] = datetime.now(timezone.utc).isoformat()
        if expected is None:
            self.message = '수동 T232 수신 — 저장된 진단 기록'
            return
        if self.mode == 'DISCOVER':
            if not data['ok'] or not (data['frozen'] or data.get('completed') or data.get('status') == 'FAILED') or not data['oldest_seq'] or data['newest_seq'] < data['oldest_seq']:
                self.stop('다운로드 불가 — frozen 기록 필요 (empty/live/sequence wrap)')
                return
            self.bounds = (data['run'], data['oldest_seq'], data['newest_seq'])
            self.download_states[(self.session, data['run'], record_type)] = 'PENDING'
            self.cursor = data['oldest_seq']
            self.mode = 'DUMP'
        elif self.mode == 'DUMP':
            if not data['ok']:
                self.stop('INCOMPLETE — 기록 누락; 수신한 데이터만 보존')
                return
            self.done += 1
            if self.cursor == data['newest_seq']:
                self.download_states[(self.session, data['run'], record_type)] = 'COMPLETE'
                if self.remaining_types:
                    self.record_type = self.remaining_types.pop(0)
                    self.mode = 'DISCOVER'
                    self.done = 0
                    return
                self.mode = 'IDLE'
                self.download_status = 'COMPLETE'
                self.message = f'완료 — 저장 기록 {self.done}/{data["count"]}개 수신'
                return
            self.cursor += 1
        elif self.mode == 'LATEST':
            self.mode = 'IDLE'
            self.message = '최신 저장 샘플 수신 (실시간 자세 아님)' if data['ok'] else 'WAITING / 기록 없음 또는 seq 유실'
            return
        if self.mode == 'DUMP':
            self.message = f'저장 기록 다운로드 {self.done}/{data["count"]} — 2 Hz 이하, 제어 우선'

    def archive_current(self) -> None:
        if self.records:
            self.archives.append(self.export_current())
        self.records.clear()
        self.metas.clear()

    def rows(self, selected: str | None = None) -> list[dict[str, Any]]:
        selected = selected or self.view_type
        rows = [dict(r) for r in self.records.values()
                if selected == 'merged' or r.get('record_type', 'detailed') == selected]
        rows.sort(key=lambda r: (r['timestamp_us'], r.get('record_type', 'detailed'), r['seq']))
        previous: dict[str, dict[str, Any]] = {}
        for row in rows:
            kind = row.get('record_type', 'detailed')
            old = previous.get(kind)
            row['missing_before'] = bool((old and (row['seq'] != old['seq']+1 or
                row['timestamp_us']-old['timestamp_us'] > row.get('sample_interval_us', 20000)*1.5)) or
                (not old and kind == 'detailed' and row.get('overwritten', 0)) or
                (kind == 'long_term' and row.get('truncated') and row['terminal']))
            previous[kind] = row
        return rows

    def export_current(self) -> list[dict[str, Any]]:
        rows = self.rows('merged')
        for row in rows:
            kind = row.get('record_type', 'detailed')
            meta = self.metas.get(kind, {})
            row['download_status'] = self.download_states.get((row['session'], row['run'], kind), self.download_status)
            row['capture_status'] = meta.get('status', row.get('capture_status'))
            for field in ('start_us', 'end_us', 'terminal_reason', 'truncated', 'overwritten', 'dropped'):
                row[field] = meta.get(field, row.get(field))
        return rows

    def export_rows(self) -> list[dict[str, Any]]:
        # Previous sessions/runs remain downloadable locally after disconnect or
        # ring replacement; graphs only show the current run, never join runs.
        return [dict(r) for archive in self.archives for r in archive] + self.export_current()


def write_csv(path: str | Path, rows: list[dict[str, Any]]) -> None:
    with open(path, 'w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS, extrasaction='ignore')
        writer.writeheader()
        for row in rows:
            writer.writerow({**row, 'servo_goal_readback': 'null'})
