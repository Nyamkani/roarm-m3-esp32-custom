"""Dedicated POSITION commands and conservative GUI FSM; no serial ownership."""
from dataclasses import dataclass
import json
import math
from typing import Any
from app.joint_mapper import JointAngles, to_joint_angles, to_servo_positions

NAMES = ("base", "shoulder", "elbow", "wrist", "roll", "hand")
STATES = {"IDLE", "ACCEPTED", "RUNNING", "SETTLED", "REJECTED", "INTERRUPTED", "UNKNOWN",
          "STOP_REQUESTED", "STOPPING", "SETTLING", "STOPPED_HOLD"}
STOP_STATES = {"STOP_REQUESTED", "STOPPING", "SETTLING"}
ACTIVE_STATES = STOP_STATES | {"ACCEPTED", "RUNNING"}
FRESH = 2.0


def target_payload(degrees: tuple[float, ...]) -> dict[str, Any]:
    if len(degrees) != 6 or any(type(v) not in (int, float) or not math.isfinite(v) for v in degrees):
        raise ValueError("6개 유한한 degree 값이 필요합니다")
    radians = tuple(math.radians(v) for v in degrees)
    try:
        raw = to_servo_positions(JointAngles(*radians))
    except (ValueError, OverflowError) as exc:
        raise ValueError("관절 범위/float32 경계 오류; 자동 보정하지 않습니다") from exc
    low, high = (0,1023,1023,1024,1023,0,700), (4095,3071,3071,3071,3071,4095,3396)
    if any(not lo <= v <= hi for v, lo, hi in zip(raw, low, high)):
        raise ValueError("Firmware MOVE raw 범위 초과")
    return dict(T=102, **dict(zip(NAMES, radians)))


def validate_position_response(data: dict[str, Any]) -> dict[str, Any]:
    t = data.get('T')
    if type(t) is not int or t not in (240, 241):
        raise ValueError("Invalid position reply T")
    for key, typ in (('ok', bool), ('status', str), ('output_enabled', bool), ('move_status', str), ('reason', str)):
        if type(data.get(key)) is not typ:
            raise ValueError(f"T{t}: invalid {key}")
    if data['move_status'] not in STATES or data['status'] not in ('QUERY','CONFIGURED','ACCEPTED','NOT_ALLOWED','INVALID_REQUEST'):
        raise ValueError("Unknown firmware MOVE status")
    if data['ok'] != (data['status'] in ('QUERY','CONFIGURED','ACCEPTED')):
        raise ValueError("Inconsistent position reply")
    if t == 240:
        if (any(type(data.get(k)) is not int for k in ('max_speed','min','max')) or
                data['min'] != 10 or data['max'] != 300 or not 10 <= data['max_speed'] <= 300 or
                data.get('request_status') not in STATES):
            raise ValueError("Invalid speed/request status")
    return data


@dataclass(frozen=True)
class PositionRequest:
    kind: str
    expires_at: float
    values: tuple[float, ...] = ()

    def encode(self, now: float) -> tuple[int, bytes]:
        if not math.isfinite(self.expires_at) or now >= self.expires_at:
            raise ValueError("POSITION 승인 만료; 재검사 필요")
        if self.kind == 'move':
            data = target_payload(self.values)
        elif self.kind == 'speed':
            if len(self.values) != 1 or type(self.values[0]) is not int or not 10 <= self.values[0] <= 300:
                raise ValueError("속도는 10..300 정수")
            data = {'T':240, 'max_speed':self.values[0]}
        elif self.kind == 'stop':
            if self.values: raise ValueError('Unexpected STOP values')
            data = {'T':241, 'cmd':1}
        elif self.kind in ('query240', 'query241'):
            if self.values: raise ValueError('Unexpected query values')
            data = {'T':int(self.kind[5:])}
        else:
            raise ValueError('Unknown dedicated POSITION request')
        return data['T'], (json.dumps(data, separators=(',', ':'), allow_nan=False)+'\n').encode()

    def validate_reply(self, data: dict[str, Any]) -> None:
        validate_position_response(data)
        t = 241 if self.kind in ('stop', 'query241') else 240
        expected = {'stop':'ACCEPTED', 'speed':'CONFIGURED'}.get(self.kind, 'QUERY')
        if data['T'] != t or data['status'] not in (expected, 'NOT_ALLOWED', 'INVALID_REQUEST'):
            raise ValueError('Wrong/late POSITION response for outstanding request')


class PositionController:
    def __init__(self) -> None:
        self.connected = False
        self.phase = 'IDLE'
        self.state = 'DISCONNECTED'
        self.message = 'Refresh로 실제 T211/T240/T241을 조회하세요'
        self.cache: dict[int, tuple[dict, float]] = {}
        self.feedback: tuple[dict, float] | None = None
        self.uncertain = False
        self.execution = False
        self.kind = ''
        self.values: tuple[float, ...] = ()
        self.queue: list[int] = []
        self.waiting: int | str | None = None
        self.deadline = 0.0
        self.next_due = 0.0
        self.poll_index = 0
        self.last_target: tuple[int, ...] | None = None
        self.resume = False
        self.single_joint: int | None = None
        self.seen_progress = False
        self.ack_at: float | None = None

    @property
    def reserved(self) -> bool:
        return self.execution or self.uncertain or self.phase != 'IDLE'

    def fail(self, reason: str) -> None:
        self.uncertain = True
        self.execution = False
        self.phase, self.state, self.message = 'IDLE', 'UNKNOWN', reason + ' — 정지/토크 OFF 확인 불가'
        self.queue.clear(); self.waiting = None; self.ack_at = None

    def connection(self, connected: bool) -> None:
        if self.reserved:
            self.fail('연결 변경; 이전 명령 자동 재전송 없음')
        self.connected = connected
        self.cache.clear(); self.feedback = None
        if not self.uncertain: self.state = 'NOT_READY' if connected else 'DISCONNECTED'

    def fresh(self, t: int, now: float) -> bool:
        return t in self.cache and 0 <= now-self.cache[t][1] <= FRESH

    def allowed(self, kind: str, control: Any, now: float) -> str | None:
        if not self.connected: return '연결되지 않았습니다'
        if control.active or control.sync_phase != 'IDLE': return 'Manual Control 작업/재동기화 중'
        if control.requires_reconcile: return 'Manual Control UNKNOWN 재동기화 필요'
        if self.uncertain: return 'UNKNOWN: Position Refresh/Reconcile 필요'
        if not control.fresh(now): return '최신 T211 필요'
        status = control.status
        if kind == 'speed':
            if self.execution: return 'MOVE 실행 중'
            return None if status.get('state') == 'DISARMED' else '속도 설정은 DISARMED에서만 가능'
        if status.get('state') != 'ARMED' or status.get('control_mode') != 'POSITION': return 'ARMED / POSITION 필요'
        if status.get('application_ready') is not True:
            return 'Application NOT_READY: ' + str(status.get('application_ready_reason', 'UNKNOWN'))
        if status.get('calibration_valid') is not True and status.get('calibration_bypass_active') is not True:
            return 'calibration_valid=false/unknown (development bypass OFF/unknown)'
        for field in ('move_allowed','initialization_complete'):
            if status.get(field) is not True: return f'{field}=false/unknown'
        if not all(self.fresh(t, now) for t in (240,241)): return '최신 T240/T241 필요'
        if any(self.cache[t][0]['ok'] is not True for t in (240,241)): return 'T240/T241 조회 실패'
        if kind == 'stop' and self.cache[240][0]['output_enabled'] is not True: return 'T240 physical output gate OFF'
        gate = 241 if kind == 'stop' else 240
        if self.cache[gate][0]['output_enabled'] is not True: return f'T{gate} physical output gate OFF'
        if self.state in STOP_STATES or self.state == 'UNKNOWN': return f'{self.state}: 신규 요청 차단'
        if kind == 'stop' and self.state != 'RUNNING': return 'STOP은 RUNNING에서만 가능'
        if kind == 'move' and self.state == 'ACCEPTED': return '이전 MOVE 실행 확인 대기'
        return None

    def start(self, kind: str, values: tuple, control: Any, now: float, *, resume: bool = False, single_joint: int | None = None) -> None:
        if self.phase != 'IDLE': raise ValueError('이전 POSITION 요청 처리 중')
        reason = self.allowed(kind, control, now)
        if reason: raise ValueError(reason)
        PositionRequest(kind, now+1, values).encode(now)
        if resume:
            if self.state != 'STOPPED_HOLD': raise ValueError('Resume requires STOPPED_HOLD')
            if self.last_target == self.raw_target(values):
                raise ValueError('중단된 목표와 같은 T102는 Resume할 수 없습니다; 새 목표를 입력하세요')
        self.resume, self.single_joint = resume, single_joint
        self.kind, self.values = kind, values
        self.phase, self.queue = 'PRECHECK', [211,240,241] + ([221] if single_joint is not None else [])
        self.deadline = now+30
        self.message = '접수 / 승인 전 새 T211/T240/T241 조회 대기'

    def reconcile(self, control: Any, now: float) -> None:
        if not self.connected or self.phase != 'IDLE' or control.active or control.sync_phase != 'IDLE':
            raise ValueError('연결 및 다른 작업 완료를 확인하세요')
        self.phase, self.queue = 'SYNC', [211,240,241]
        self.deadline = now+10
        self.message = '읽기 전용 상태 재동기화; 명령 재실행 없음'

    def confirm(self, yes: bool, now: float) -> None:
        if self.phase != 'CONFIRM': return
        if not yes:
            self.phase = 'IDLE'; self.message = 'CANCELLED — 명령 미전송'; return
        self.phase, self.queue = 'VERIFY', [211,240,241] + ([221] if self.single_joint is not None else [])
        self.deadline = now+10
        self.message = '승인 후 새 상태 재검증'

    def request(self, control: Any, now: float) -> PositionRequest | int | None:
        if not self.connected or self.waiting is not None: return None
        if self.phase not in ('IDLE','CONFIRM') and now >= self.deadline:
            self.fail('POSITION 작업 Timeout'); return None
        if self.queue:
            t = self.queue.pop(0); self.waiting = t
            return t if t == 211 else PositionRequest('query'+str(t), now+1)
        if self.phase == 'SEND':
            if self.single_joint is not None:
                try: self.check_single_target(now)
                except ValueError as exc:
                    self.phase='IDLE'; self.message='전송 취소: '+str(exc); return None
            if self.resume and self.state != 'STOPPED_HOLD':
                self.phase='IDLE'; self.message='Resume 상태 변경; 전송 취소'; return None
            reason = self.allowed(self.kind, control, now)
            if (reason or control.status_at is None or now-control.status_at >= 1 or
                    any(not self.fresh(t,now) or now-self.cache[t][1]>=1 for t in (240,241))):
                self.phase = 'IDLE'; self.message = '전송 취소: '+(reason or '최종 승인 만료'); return None
            self.waiting, self.phase = 'action', 'ACK'
            self.message = 'SENDING / ACK 대기 — 완료 아님'
            return PositionRequest(self.kind, min(control.status_at, self.cache[240][1], self.cache[241][1])+1, self.values)
        if self.phase == 'IDLE' and self.execution and now >= self.next_due:
            if self.ack_at is not None and now-self.ack_at>8 and not self.seen_progress:
                self.fail('새 MOVE 실행 증거 부족; 과거 완료와 구분 불가'); return None
            commands = (211,240,241,221)
            t = commands[self.poll_index % 4]; self.poll_index += 1
            self.next_due = now+.3; self.waiting=t
            return t if t in (211,221) else PositionRequest('query'+str(t), now+1)
        return None

    def ack(self, data: dict, now: float) -> None:
        if self.phase != 'ACK' or self.waiting != 'action':
            self.fail('Unexpected POSITION ACK'); return
        self.waiting=None; self.phase='IDLE'
        if data.get('ok') is not True:
            self.message = 'Command rejected: '+str(data.get('status'))
            return
        if self.kind == 'speed':
            self.message='속도 설정 완료 (RAM only)'; return
        if self.kind == 'move': self.last_target = self.raw_target(self.values)
        self.execution=True; self.ack_at=now; self.seen_progress=self.kind=='stop'
        self.state = 'ACCEPTED' if self.kind=='move' else 'STOP_REQUESTED'
        self.message='ACK_ACCEPTED — 실제 완료 아님'
        self.next_due=now

    def response(self, data: dict, control: Any, now: float) -> None:
        t=data.get('T')
        if t == 221:
            self.feedback=(data,now) if data.get('ok') is True else None
        if t in (240,241):
            validate_position_response(data)
            self.cache[t]=(dict(data),now)
        if self.phase=='ACK' and self.waiting=='action' and t in (240,241):
            self.ack(data,now); return
        if self.waiting == t:
            self.waiting=None
        if t in (240,241) and data.get('ok') is True:
            fw=data['move_status']
            if self.uncertain and self.phase!='SYNC':
                return # Only explicit full reconciliation may clear uncertainty.
            if fw=='UNKNOWN': self.fail('Firmware UNKNOWN: '+data['reason']); return
            if self.execution and self.ack_at is not None and now>=self.ack_at:
                if fw in ACTIVE_STATES:
                    self.seen_progress=True
                elif fw in ('SETTLED','STOPPED_HOLD'):
                    if not self.seen_progress:
                        self.fail('새 작업 완료 증거 부족 (이전 완료 가능)'); return
                    self.execution=False; self.ack_at=None
                elif fw in ('REJECTED','INTERRUPTED'):
                    self.execution=False; self.ack_at=None
                elif fw=='IDLE':
                    self.fail('실행 중 firmware IDLE: 재부팅/상태 불확실'); return
            if fw in ACTIVE_STATES: self.execution=True
            self.state=fw
            self.message=f'{fw} / {data["reason"]} — HOLD는 Torque OFF가 아닙니다'
        if t==211 and self.execution and control.status.get('state')!='ARMED':
            self.fail('MOVE 중 Motor FSM 변경'); return
        if self.phase in ('PRECHECK','VERIFY','SYNC') and not self.queue and self.waiting is None:
            if not all(self.fresh(t,now) and self.cache[t][0]['ok'] for t in (240,241)) or not control.fresh(now):
                self.fail('상태 재조회 실패'); return
            if self.phase=='SYNC':
                self.uncertain=False; self.state=self.cache[241][0]['move_status']
                self.execution=self.state in ACTIVE_STATES
                self.seen_progress=self.execution; self.ack_at=None
                self.phase='IDLE'; self.message='펌웨어 재동기화 완료; 이전 명령 재실행 없음'; return
            reason=self.allowed(self.kind,control,now)
            if self.resume and self.state != 'STOPPED_HOLD': reason='Resume 상태 변경; 취소'
            if self.single_joint is not None:
                try: self.check_single_target(now)
                except ValueError as exc: reason=str(exc)
            if reason:
                self.phase='IDLE'; self.message='상태 변경으로 취소: '+reason; return
            self.phase='CONFIRM' if self.phase=='PRECHECK' else 'SEND'

    @staticmethod
    def raw_target(values: tuple) -> tuple[int, ...]:
        payload = target_payload(values)
        return to_servo_positions(JointAngles(*(payload[n] for n in NAMES)))

    def single_target(self, index: int, value: float, now: float) -> tuple[float, ...]:
        if type(index) is not int or not 0 <= index < 6: raise ValueError('Invalid joint selection')
        values = list(self.load_feedback(now))
        values[index] = value
        result = tuple(values)
        self._check_held_joints(result, index, now)
        return result

    def _check_held_joints(self, values: tuple, index: int, now: float) -> None:
        self.load_feedback(now)  # freshness, mapping and range, no clipping
        data = self.feedback[0]
        if any(abs(v)>50 for v in data['velocities']): raise ValueError('단일 관절 기준 피드백이 움직이는 중입니다')
        raw = self.raw_target(values)
        actual = data['positions']
        if abs(actual[1]+actual[2]-4094)>10: raise ValueError('Shoulder 시작 coupling 범위 초과')
        selected = ({0}, {1,2}, {3}, {4}, {5}, {6})[index]
        if any(abs(raw[i]-actual[i])>2 for i in range(7) if i not in selected):
            raise ValueError('유지 관절 목표가 현재 T221과 2 counts 초과; 자동 보정하지 않습니다')

    def check_single_target(self, now: float) -> None:
        self._check_held_joints(self.values, self.single_joint, now)

    def load_feedback(self, now: float) -> tuple[float, ...]:
        if not self.connected or self.feedback is None: raise ValueError('유효 T221 미수신')
        data,at=self.feedback
        if now<at or now-at+data['oldest_age_us']/1e6>.5: raise ValueError('T221 STALE; 현재 위치 불러오기 거부')
        q=to_joint_angles(tuple(data['positions']))
        degrees=tuple(math.degrees(v) for v in q.values())
        target_payload(degrees)
        return degrees
