"""Bounded T233 lifecycle; no transport and no servo writes."""
from copy import deepcopy
from typing import Any

FIELDS = ('operating_mode goal_position position_p position_i position_d deadband_positive '
          'deadband_negative goal_speed acceleration torque_limit torque_enable max_torque phase '
          'firmware_major firmware_minor servo_version_major servo_version_minor').split()
FEEDBACK_FIELDS = 'present_position present_current present_load present_voltage servo_status'.split()
DISPLAY_FIELDS = [*FIELDS, *FEEDBACK_FIELDS]


def validate_registers(d: dict[str, Any]) -> dict[str, Any]:
    if type(d.get('ok')) is not bool or d.get('status') not in (
            'IDLE', 'ACCEPTED', 'BUSY', 'COMPLETE', 'FAILED', 'NOT_ALLOWED', 'INVALID_REQUEST', 'FORMAT_ERROR'):
        raise ValueError('T233 invalid status/ok')
    if d['status'] in ('INVALID_REQUEST', 'FORMAT_ERROR'):
        return d
    for key in ('id', 'request_seq'):
        if type(d.get(key)) is not int or d[key] < 0:
            raise ValueError(f'T233 invalid {key}')
    if 'values' not in d:
        if d['status'] not in ('ACCEPTED', 'BUSY', 'NOT_ALLOWED') or type(d.get('timestamp_us')) is not int:
            raise ValueError('T233 invalid acceptance response')
        return d
    for key in ('requested_us', 'completed_us'):
        if type(d.get(key)) is not int or d[key] < 0:
            raise ValueError(f'T233 invalid {key}')
    if type(d.get('active')) is not bool or not isinstance(d.get('reason'), str):
        raise ValueError('T233 invalid lifecycle')
    if any(not isinstance(d.get(k), dict) for k in ('values', 'sampled_us', 'errors')):
        raise ValueError('T233 missing register maps')
    # Old firmware lacks these five fields. If any part is present, require
    # a complete value/time/error entry rather than silently accepting damage.
    present_fields = [key for key in FEEDBACK_FIELDS if any(key in d[m] for m in ('values', 'sampled_us', 'errors'))]
    for key in [*FIELDS, *present_fields]:
        value = d['values'].get(key)
        if key not in d['values'] or (value is not None and (type(value) is not int or not 0 <= value <= 65535)):
            raise ValueError(f'T233 invalid raw {key}')
        if type(d['sampled_us'].get(key)) is not int or d['sampled_us'][key] < 0:
            raise ValueError(f'T233 invalid sample time {key}')
        if value is None and not isinstance(d['errors'].get(key), str):
            raise ValueError(f'T233 missing error {key}')
    if d['values'].get('velocity_limit', 'missing') is not None or d['errors'].get('velocity_limit') != 'UNSUPPORTED':
        raise ValueError('T233 invalid unsupported field')
    if d['status'] == 'COMPLETE' and (not d['ok'] or d['active'] or any(d['values'][k] is None for k in [*FIELDS, *present_fields])):
        raise ValueError('T233 incomplete COMPLETE')
    return d


class RegisterDiagnostics:
    def __init__(self) -> None:
        self.phase = 'IDLE'
        self.message = 'Servo ID 선택 후 Register Read — DISARMED / ARMED / ERROR에서 읽기 전용'
        self.servo_id = 14
        self.sequence: int | None = None
        self.deadline = self.next_due = 0.0
        self.requested_us = 0
        self.snapshot_requested: int | None = None
        self.snapshot: dict[str, Any] | None = None
        self.current = False

    @property
    def active(self) -> bool:
        return self.phase in ('PRECHECK', 'WAIT_STATUS', 'SUBMIT', 'WAIT_ACCEPT', 'POLL', 'WAIT_RESULT')

    def blocked(self, control: Any, now: float) -> str:
        if not control.connected:
            return '연결이 필요합니다.'
        if control.active or control.sync_phase != 'IDLE':
            return 'Manual Control / 상태 동기화 작업이 대기 중입니다.'
        if not control.fresh(now):
            return '최신 T211 확인이 필요합니다. 상단 T211 또는 상태 갱신을 사용하세요.'
        state = control.status.get('state')
        if state not in ('DISARMED', 'ARMED', 'ERROR'):
            return 'DISARMED / ARMED / ERROR 상태에서만 조회할 수 있습니다.'
        if state == 'DISARMED' and control.status.get('torque_off_verified') is not True:
            return 'DISARMED에서는 Torque OFF 검증이 필요합니다.'
        return ''

    def start(self, servo_id: int, control: Any, now: float) -> None:
        reason = self.blocked(control, now)
        if self.active or reason or type(servo_id) is not int or servo_id not in range(11, 18):
            raise ValueError(reason or '이미 조회 중이거나 잘못된 Servo ID입니다.')
        self.servo_id, self.sequence = servo_id, None
        self.phase, self.message = 'PRECHECK', '접수 — 새로운 T211 안전 상태 확인 대기'
        self.current = False
        self.deadline = now + 10.0
        self.requested_us = 0
        self.snapshot_requested = None

    def stop(self, reason: str, status: str = 'UNKNOWN') -> None:
        self.phase, self.message, self.current = status, reason, False

    def request(self, control: Any, now: float) -> dict[str, int] | None:
        if not self.active:
            return None
        if now >= self.deadline:
            self.stop('조회 시간 초과 — 자동 재시도 없음; 이전 결과 보존')
            return None
        if control.active or control.sync_phase != 'IDLE':
            self.stop('제어 요청 우선 처리 — 진단 추적 중단, 이전 결과 보존')
            return None
        if self.phase == 'PRECHECK':
            self.phase = 'WAIT_STATUS'
            return {'T': 211}
        if self.phase == 'SUBMIT':
            reason = self.blocked(control, now)
            if reason:
                self.stop(reason, 'NOT_ALLOWED')
                return None
            self.phase = 'WAIT_ACCEPT'
            return {'T': 233, 'id': self.servo_id}
        if self.phase == 'POLL' and now >= self.next_due:
            self.phase = 'WAIT_RESULT'
            return {'T': 233}
        return None

    def response(self, d: dict[str, Any], control: Any, now: float) -> None:
        if d.get('T') == 211 and self.phase == 'WAIT_STATUS':
            reason = self.blocked(control, now)
            if reason:
                self.stop(reason, 'NOT_ALLOWED')
            else:
                self.phase, self.message = 'SUBMIT', 'T211 확인 — Register Read 전송 대기'
            return
        if d.get('T') != 233 or not self.active:
            return
        validate_registers(d)
        if self.phase == 'WAIT_ACCEPT':
            if 'values' in d or d.get('id') != self.servo_id:
                self.stop('요청 접수 응답 불일치 — 재부팅/다른 요청 가능')
                return
            if d['status'] != 'ACCEPTED':
                self.stop('UART가 사용 중이어서 조회하지 못했습니다.' if d['status'] == 'BUSY'
                          else '펌웨어가 조회를 허용하지 않았습니다: ' + d['status'], d['status'])
                return
            if not d['ok'] or not d['request_seq']:
                self.stop('잘못된 ACCEPTED 응답')
                return
            self.sequence = d['request_seq']
            self.requested_us = d['timestamp_us']
            self.phase, self.message = 'POLL', 'ACCEPTED — 조회 완료 대기'
            self.next_due = now + .5
            return
        if self.phase != 'WAIT_RESULT':
            self.stop('예상하지 않은 T233 응답')
            return
        if ('values' not in d or d.get('id') != self.servo_id or d.get('request_seq') != self.sequence
                or not 0 <= self.requested_us - d.get('requested_us', 0) <= 2_000_000
                or (self.snapshot_requested is not None and d.get('requested_us') != self.snapshot_requested)
                or (d.get('completed_us', 0) and d['completed_us'] < self.requested_us)):
            self.stop('request_seq / ID / 시각 불일치 — 재부팅 또는 다른 요청; 이전 결과 보존')
            return
        self.snapshot_requested = d['requested_us']
        if d['active'] and d['status'] in ('ACCEPTED', 'BUSY'):
            self.phase, self.next_due = 'POLL', now + .5
            self.message = 'BUSY — 펌웨어 레지스터 조회 진행 중'
            return
        if d['status'] not in ('COMPLETE', 'FAILED', 'NOT_ALLOWED', 'BUSY') or d['active'] or not d['completed_us']:
            self.stop('종료 응답 상태 불일치 — 재부팅 가능, 이전 결과 보존')
            return
        self.snapshot, self.current = deepcopy(d), True
        self.phase = d['status']
        self.message = ('조회가 완료됐습니다.' if d['status'] == 'COMPLETE' else
                        'UART가 사용 중이어서 조회하지 못했습니다 (UART_OR_CONTROL_BUSY).' if d['reason'] == 'UART_OR_CONTROL_BUSY' else
                        f"{d['status']}: {d['reason']} — 실패 항목 확인; 자동 재시도 없음")
