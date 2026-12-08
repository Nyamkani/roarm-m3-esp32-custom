# T242 단일 ST3215 Hardware Calibration 시험

## 범위 및 활성화

기본 `MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE=0`: T242 조회만 가능하며 실행은 TEST_DISABLED.
별도 유지보수 시험 빌드에서만 컴파일 정의를 1로 지정한다. 이 빌드는 부팅부터
일반 ARM/HOME/PARK/MOVE를 차단한다. MCU 재부팅으로 시험 이미지의 동작 차단은
풀리지 않는다. NVS를 변경하지 않으므로 일반 이미지로 교체할 때는 하드웨어 Offset과
기존 2047 JointMapper의 정합을 별도 검증해야 한다. 기존 Calibration Valid/Bypass를
변경하거나 정상 보정으로 표시하지 않는다. 이번 개발에서는 기본값을 유지한다.

```json
{"T":242,"id":14,"approve":true}
{"T":242}
```

첫 명령은 명시적인 시험 승인과 mailbox 접수이며 완료가 아니다. 두 번째 명령은
메모리 Snapshot 조회이고 UART1을 사용하지 않는다. `id`는 11/14/15/16/17만 허용한다.
12/13 및 Broadcast는 차단한다. 추가 필드, 중복 키, 숫자 approve, 승인 누락은 거부한다.
새 실행은 DISARMED 및 기존 Torque OFF 검증, UART idle, Parameter FSM 비동작,
T233/일반 MOVE/다른 제어 요청 없음이 필요하다. ServoTask에서 다시 검사한다.
WRITE 경로에 들어간 뒤에는 세션 내 재실행을 허용하지 않는다. 자동 반복/복원 없음.

## UART 및 API

`ST3215ParameterFSM::BeginHardwareCalibration(id, explicitly_approved)`는 일반
SetTorqueEnable/Begin과 분리된다. 일반 Begin의 Torque 허용값은 여전히 0/1이며,
Offset/EEPROM Lock WRITE도 허용하지 않는다. 전용 경로는 Torque Enable 주소40 READ로
0을 확인한 뒤 WRITE(0x03), 주소40(0x28), 값128(0x80)을 한 번 보낸다.
예: ID14 패킷 `FF FF 0E 04 03 28 80 42`. ACK를 반드시 기다리되 return-level 0 등으로
ACK가 없으면 RESPONSE_UNCERTAIN이다. ACK만으로 보정 완료를 판정하지 않는다.
기존 serializer/parser, TX wait(2ms), 응답 Timeout(5ms)을 재사용한다.
EEPROM unlock/lock, Goal/Torque 0/1 WRITE, Offset 직접 WRITE는 수행하지 않는다.

제조사 중위 보정 방식과 2048 기대값은 기존 조사 및
[Waveshare ST3215 자료](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents)를
기준으로 한다. 장착된 Firmware 3.9/Servo 9.3에서 실제 EEPROM 반영, Torque/Goal 변화,
재부팅 유지 여부는 아직 검증되지 않았다. Host의 가상 2048 응답은 실기 증거가 아니다.

CommandTask는 요청과 Snapshot만 다룬다. ServoTask가 기존 ParameterFSM을 순차 Poll한다.
Trial 동안 다른 UART transaction을 시작하지 않는다. 제어 주기 상수는 변경하지 않으나
DISARMED에서 시험 READ/WRITE 동안 일반 피드백 조회는 일시 중지된다(정확한 100Hz
피드백 지속을 보장하지 않음). 제어 요청이 들어오면 WRITE 이전에는 중단한다.
이미 전송한 WRITE는 취소할 수 없으며 사후 상태 수집만 한다. 완료 시 기존 RX_RECOVERY로
늦은 응답을 배출한다. 자동 Torque OFF/HOLD는 추가하지 않는다.

## Snapshot과 상태

`before`/`after` 각각 `values`, `sampled_us`, `errors`를 반환한다.
필드: firmware_major/minor, servo_version_major/minor, position_offset_raw,
position_offset, position_offset_encoding, eeprom_lock, present_position,
goal_position, torque_enable, present_speed_raw, servo_status, operating_mode.
Encoding은 각 before/after의 최상위 필드이며 Offset 해석은 T233과 같다.
Present Speed는 주소58~59의 unsigned wire raw를 보존하며 물리 단위를 추정하지 않는다.
필드별 READ 시각이 다르므로 원자적인 동시 측정으로 간주하지 않는다.

최상위 필드: id, request_seq, status, reason, active, test_enabled,
motion_blocked, coordinate_uncertain, requested_us/completed_us,
expected_vendor_position=2048, coordinate_alignment_verified=false.
`write`: id, address=40, value=128, tx_attempted, tx_complete, ack_received,
response_id, response_error, error, timeout, started_us/tx_us/completed_us.
response_id는 수신 헤더 관측값이며 ack_received=false이면 검증된 ACK가 아니다.
미측정 값은 null/NOT_READ이고 0으로 대체하지 않는다.

상태 흐름: ACCEPTED → PRE_READ → WRITE_PENDING → POST_READ → 종료.
종료: REJECTED, PRE_READ_FAILED, WRITE_FAILED, RESPONSE_UNCERTAIN,
POST_READ_FAILED, POST_MISMATCH, POST_VERIFIED.
POST_VERIFIED는 사후 position=2048, torque=0, status=0, POSITION mode,
lock 불변, Offset 해석 유효를 **읽어서 관찰**했음을 뜻한다. 실제 기구 기준 정합,
영구 저장, 기존 2047 좌표계 정합을 뜻하지 않는다. 위치/Goal/Offset 변화는 원본 전후
Snapshot으로 비교한다. WRITE가 시도되면 coordinate_uncertain은 보수적으로 유지하며
기존 torque_off_verified도 해제한다. 일반 동작 차단을 해제하는 명령은 제공하지 않는다.

ACK 실패 뒤에도 20ms 경계 후 사후 READ를 시도한다. 이는 EEPROM 완료 보장 대기가 아니다.
사후 READ도 실패하면 POST_READ_FAILED이고 write 안에 원래 ACK/Timeout 오류가 남는다.
필수 사전 READ 실패/모드·상태·Torque 검사 실패 시 WRITE는 0건이다.
전체 시험 Timeout 2초이며 진행 중 단일 transaction은 기존 5ms 한도로 먼저 종료한다.

## 향후 별도 승인 실기 절차 (이번 작업에서 실행하지 않음)

1. T233 Read All 원본과 기존 Offset을 외부 저장하고 기구를 지지한다.
2. ID12/13 제외 단일 서보를 선택하고 사용자가 물리 기준 자세를 설정한다.
3. 유지보수 이미지/기존 DISARMED 확인 후 명시적으로 한 번만 T242를 요청한다.
4. request_seq와 종료 응답을 보존한다. Timeout 시 재전송하지 않는다.
5. Offset/Present/Goal/Torque/Lock/Status 전후값과 실제 기구 이동을 비교한다.
6. 별도 승인된 재부팅 시험으로 EEPROM 유지 여부를 확인한다.
7. 기존 2047 좌표계에 대한 정합 절차가 승인되기 전 일반 펌웨어/동작으로 복귀하지 않는다.

사용자 실측 Offset 3155/2539/2766/886/1046/4020/4074는 비교용 외부 기록이며
펌웨어 기본값, 복구값 또는 보정값으로 하드코딩하지 않았다.

## 응답 예시 (Host 모의 결과 일부, 실제 측정값 아님)

```json
{
  "T": 242, "id": 14, "request_seq": 7,
  "status": "POST_VERIFIED", "active": false,
  "coordinate_alignment_verified": false, "motion_blocked": true,
  "before": {"values": {"position_offset_raw": 886, "position_offset": 886,
    "present_position": 2047, "goal_position": 2047, "torque_enable": 0, "eeprom_lock": 1}},
  "after": {"values": {"position_offset_raw": 2080, "position_offset": -32,
    "present_position": 2048, "goal_position": 2047, "torque_enable": 0, "eeprom_lock": 1}}
}
```

실제 응답에는 위에서 정의한 모든 측정 시각·오류·WRITE 결과·버전 필드도 포함된다.
JSON 출력용 4096 bytes는 CommandTask 전용 정적 버퍼에 두어 6144-byte Task 스택을
점유하지 않는다. Host ABI에서 Snapshot=664 bytes, Trial=688 bytes이며 고정 크기다.
실제 ESP32 Task stack high-water 및 UART 지연은 실기 미검증이다.


## UART acquisition scheduling
T242 ACCEPTED reserves its single approved mailbox, not the UART. WAIT_UART keeps
ID, request_seq and requested_us while ServoTask runs the existing feedback cycle.
The communication FSM returns at IDLE; T242 runs before the next feedback cycle.
No in-flight READ is flushed or cancelled for acquisition. The acquisition deadline
is 50 ms (30 ms cycle watchdog + 2 ms RX recovery + 18 ms scheduling margin).
Control/state/torque changes and Parameter/T233 ownership conflicts reject explicitly;
only normal communication occupancy waits. Trial's existing 2 s deadline starts on
acquisition, not ACK. WRITE timeout and no-retry policy remain unchanged.
Response adds uart_acquired_us, execution_started_us, evaluated_us and admission
(the coherent ServoTask evaluation context; valid=false before first evaluation).
requested_us preserves acceptance time; completed_us records the terminal result.
The JSON buffer is 6144 bytes. WRITE_PENDING remains the compatible name for the
CALIBRATION_WRITE phase. No T233 scheduling policy is changed.

## Normal return and general ERROR diagnostics
POST_VERIFIED drains RX for the existing 2 ms interval without counting a communication
failure. Failed/uncertain trials and all pre-existing recovery entries retain error
accounting; flush failure still enters ERROR. Torque verification stays revoked,
coordinate_uncertain and trial_consumed remain latched. T231 does not clear these.
T211 adds error_diagnostic: last ERROR context, preserved across T231 recovery until
a subsequent ERROR or MCU reboot. Codes use existing firmware enums; servo_id=0 and
feedback_age_us=-1 mean unavailable, not measured zero. uart_error=0 means no concrete
UART API error captured. FSM_ERROR is a generic fallback, not a specific root cause.

Host coverage: hardware_calibration_check runs beyond POST_VERIFIED through the
production RX drain and feedback scheduler; its feedback handlers are mocks.
communication_recovery_check executes production error accounting, snapshot,
T231 StateError, INIT double scan, PollTorque and StateReady with injected UART
and Parameter results. It covers flush/scan/torque failures and snapshot retention.
Hardware timing and physical torque verification remain untested.
GUI Recovery currently treats ERROR immediately after ACK as FAILED; no GUI change
is included. ACK is request acceptance, not proof INIT started or recovery completed.
