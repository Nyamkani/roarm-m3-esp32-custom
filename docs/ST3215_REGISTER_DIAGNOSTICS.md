# ST3215 읽기 전용 레지스터 진단 — T233

> **Documentation scope — v0.2.3 (2026-12-02):** Original DISARMED-only and NOT TESTED subsections describe their development phase. T233 was later used in supervised physical diagnostics for ID12/13 (operator-reported), and current source permits guarded DISARMED/ARMED/ERROR reads. Neither all servo configurations nor bus timing is fully validated. See [current firmware commands](CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](README.md). Historical details below are retained for traceability.

T233은 DISARMED(Torque OFF 검증), ARMED 또는 ERROR 상태에서 서보 내부 설정을 실제 READ로 조회합니다.
설정 변경, Torque 변경, EEPROM unlock/lock, 이동, 자동 Recovery를 수행하지 않습니다.
T211/T221/T229/T232와 T232 Recorder는 변경하지 않습니다.

## 공식 근거 및 지원 범위

확인일: 2026-12-02.

- [Waveshare ST3215 제품의 공식 자료 목록](https://docs.waveshare.com/ST3215_Servo/Resources-And-Documents)
  에서 직접 연결된 [ST Memory Table](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation).
- [공식 통신 프로토콜](https://docs.waveshare.com/Servo_Communication_Protocol):
  READ 0x02, ID/길이/상태/체크섬 검사, ST의 little-endian 순서.
- 로컬 `st3215.h`, `st3215.cpp`, `st3215_parameter_fsm.*`의 기존 정의와 교차 확인했습니다.
  로컬 기존 Mode=33, Torque=40/48, Goal=42, Speed=46과 일치합니다.

| JSON 값 | 주소(decimal/hex) | bytes | 영역 | wire 표현 |
|---|---|---|---|---|
| operating_mode | 33 / 0x21 | 1 | EPROM | unsigned |
| goal_position | 42 / 0x2A | 2 | SRAM | bit15 부호, raw uint16 반환 |
| position_p | 21 / 0x15 | 1 | EPROM | unsigned |
| position_i | 23 / 0x17 | 1 | EPROM | unsigned |
| position_d | 22 / 0x16 | 1 | EPROM | unsigned |
| deadband_positive | 26 / 0x1A | 1 | EPROM | unsigned |
| deadband_negative | 27 / 0x1B | 1 | EPROM | unsigned |
| goal_speed | 46 / 0x2E | 2 | SRAM | bit15 부호, raw uint16 반환 |
| acceleration | 41 / 0x29 | 1 | SRAM | unsigned |
| torque_limit | 48 / 0x30 | 2 | SRAM | unsigned |
| max_torque | 16 / 0x10 | 2 | EPROM | unsigned |
| torque_enable | 40 / 0x28 | 1 | SRAM | unsigned |
| phase | 18 / 0x12 | 1 | EPROM | bit field |
| firmware_major/minor | 0 / 0x00, 1 / 0x01 | 각 1 | RO/version 영역 | unsigned |
| servo_version_major/minor | 3 / 0x03, 4 / 0x04 | 각 1 | RO/version 영역 | unsigned |
| velocity_limit | 미확인 | — | — | null / UNSUPPORTED, 읽지 않음 |

버전 영역의 물리적 저장 매체는 위 자료만으로 단정하지 않습니다. 주소 50~54를
다른 라이브러리의 Velocity Limit 정의로 추정해서 읽지 않습니다. Deadband는 단일 값이
아니므로 양·음 방향을 분리합니다. 속도의 단위/0 의미는 phase와 모델에 의존합니다.
PID 배율, 전류/토크 환산, 속도·가속도의 물리 단위는 자동 해석하지 않습니다.
음수 Goal/Speed도 two's-complement로 변환하지 않고 **wire raw 값 그대로** 반환합니다.

이 표는 공식 ST3215 제품에서 연결한 ST 표입니다. 장착된 개별 서보의 모든 하드웨어/
펌웨어 변종이 동일하다고 실기 확인한 것은 아닙니다. 버전 bytes도 함께 읽되 임의의
모델 ID 매핑을 생성하지 않습니다. 다른 메모리 맵이 확인되면 해당 필드를 지원 목록에서
제외해야 하며, 실패한 READ를 성공한 기본값으로 대체하지 않습니다.

## API와 UART 소유권

- `BeginRawRead(id,address,size)`는 기존 Set/Verify API와 별도이며, 허용된 주소·정확한
  크기 조합만 받습니다. Raw API ID 범위는 0..253, T233은 로봇팔 ID11..17로 제한합니다.
- 별도 `RAW_READ` step에서 READ 한 건만 생성합니다. WRITE step 진입을 추가로 차단합니다.
  Return Level 검사/비교/EEPROM unlock/lock/자동 재시도는 Raw 경로에 없습니다.
- 기존 RX parser와 **5ms 응답 Timeout**, TX wait 정책을 재사용합니다. 기존 Set/Verify의
  비교, retry, RAM write/readback, EPROM relock 정책은 바꾸지 않았습니다.
- `RawReadSnapshot`은 raw value, valid, error, ID/address/size, sequence, 완료 시각을
  값 복사로 반환합니다. 다음 Begin/Set/Verify는 마지막 Raw 결과를 초기화하지 않으며,
  이미 반환된 복사본은 후속 완료에도 변하지 않습니다. 이 API는 ServoTask 전용입니다.
- CommandTask는 mailbox 등록과 `SharedSnapshot` 복사만 합니다. Parameter FSM/Poll/UART를
  호출하지 않습니다. ServoTask가 각 결과를 자체 고정 배열에 복사한 후 다음 READ를 시작합니다.
  Snapshot은 portMUX 보호 하에 복사하고, JSON은 잠금을 해제한 CommandTask에서 출력합니다.

## 실행 조건 및 제어 충돌 정책

요청 및 ServoTask 실행 시 DISARMED+Torque OFF 검증 또는 ARMED 또는 ERROR를 허용합니다.
ARMED/ERROR에서는 feedback_valid, move_allowed, initialization_complete, Torque OFF 검증을
진단 허용 조건으로 사용하지 않습니다. ERROR 해제/안전 플래그 복원/자동 Torque 변경도 하지 않습니다.
HOMING/PARKING은 BUSY, ARMING/DISARMING/FAULT_HOLD/INIT/BOOT_RECOVERY는 NOT_ALLOWED입니다.
ServoTask가 ARM preflight 없음, 제어 요청 없음, Communication FSM IDLE 및 Parameter FSM
비동작 상태를 다시 확인합니다. 미완료 Parameter transaction이 있는 ERROR는 여전히 BUSY입니다.
Parameter FSM의 SUCCESS/FAILED는 완료된 비동작 상태이며, 미해결 EEPROM unlock은
BeginRawRead 내부에서 추가 거부됩니다.

CommandTask의 ACCEPTED는 mailbox 접수일 뿐입니다. 실제 처리 시 다른 UART transaction이
진행 중이면 **BUSY / active:false**로 끝나며 임의 재시도하지 않습니다. 상태/torque 조건이
바뀌면 NOT_ALLOWED로 끝납니다. 사용자가 상태 확인 후 명시적으로 다시 요청해야 합니다.

T210 ARM은 진단 busy 동안 MOTOR_UNAVAILABLE로 거부합니다. ARMED에서 HOME/PARK 등
제어 요청이 들어오면 진행 중 READ 하나를 마친 뒤 나머지 진단을 중단하고 제어 FSM에 양보합니다. 내부 제어 요청/상태 변경이 진단 도중
감지되면 이미 송신한 READ의 응답/Timeout까지 처리하고 나머지 진단을 중단합니다.
제어 요청을 진단 코드가 소비·실행·재전송하지 않습니다. OFF도 자동 발생시키지 않습니다.

한 번에 하나의 UART transaction만 유지합니다. 각 READ 사이 최소 10ms를 양보하여
기존 피드백 FSM이 진행하게 합니다. 통신의 기존 10ms 목표 주기, cycle Timeout,
30ms freshness 조건은 변경하지 않습니다. 진단은 허용 상태의 idle 경계에서만 추가되며,
진행 중인 피드백 패킷은 중단하지 않습니다. 추가 READ의 서비스 시간만큼 DISARMED/ARMED에서
새 피드백 cycle 시작의 지터는 발생할 수 있습니다. 실기에서 정확한 100Hz deadline을
보장했다고 주장하지 않습니다. 동작 중 HOME/PARK 통신 경로에는 진단 READ를 넣지 않습니다.
전체 진단에만 2초 제한을 두어 idle을 얻지 못해도 무기한 BUSY가 남지 않게 합니다.
기존 요청의 Timeout을 앞당기거나 변경하지 않습니다.

## T233 요청과 응답

ID14의 새 조회를 명시적으로 접수:

```json
{"T":233,"id":14}
```

접수 응답 형식(시각/번호는 설명용):

```json
{"T":233,"ok":true,"id":14,"request_seq":1,"status":"ACCEPTED","timestamp_us":1000000}
```

그 뒤에는 **id 없이** 저장 Snapshot을 조회합니다. 이 요청은 UART READ를 추가하지 않습니다.

```json
{"T":233}
```

`id`를 넣어 반복하면 새로운 조회 요청이므로 polling에는 사용하지 마세요.
`cmd`, `value`, `address`, `size`, 중복 key, bool/fractional/out-of-range ID는 거부합니다.
별도 임의 레지스터 접근 명령은 제공하지 않습니다.

| 응답 | 의미 |
|---|---|
| request_seq, id | boot-local 요청 번호와 서보 ID. 즉시 거부는 번호 0 |
| status | IDLE / ACCEPTED / BUSY / COMPLETE / FAILED / NOT_ALLOWED |
| active | 실제 대기/조회 중. BUSY여도 false이면 admission 거부로 종료됨 |
| requested_us, completed_us | ESP monotonic 시각. 진행 중 완료 시각은 0 |
| reason | 전체 종료 사유. NONE, UART_OR_CONTROL_BUSY, STATE_OR_TORQUE_NOT_ALLOWED, CONTROL_PENDING_OR_STATE_CHANGED, DIAGNOSTIC_TIMEOUT 등 |
| values | 실제 성공한 READ raw 정수. 미수신/실패/미지원은 null |
| sampled_us | 각 READ 완료 시각. 미시도는 0. 실패는 실패 확인 시각이지 유효 측정이 아님 |
| errors | 실패/미시도/미지원 필드만 표시. TIMEOUT / INVALID_RESPONSE / IO_ERROR / NOT_ALLOWED / NOT_READ / UNSUPPORTED |

COMPLETE의 `ok:true`는 **지원하는 22개 레지스터 READ가 모두 성공**했다는 뜻입니다.
velocity_limit의 UNSUPPORTED는 항상 명시되며 지원하지 않는 항목까지 읽었다는 뜻은 아닙니다.
하나라도 READ 실패하면 FAILED/ok:false이고 성공했던 앞부분만 raw로 남깁니다.
이를 전체 성공으로 처리하지 않습니다. 나머지는 null/NOT_READ입니다.
Snapshot은 다음 명시적 조회 접수 또는 재부팅까지 보존됩니다. 재부팅 전후 request_seq는
고유하지 않습니다. 결과 없음은 IDLE이며 어떤 가상 설정값도 생성하지 않습니다.

Raw READ 실패 후에는 기존 RX_RECOVERY drain/error 정책을 재사용하여 늦은 응답이
다음 feedback/ARM 검증으로 잘못 쓰이지 않게 합니다. 반복 UART 오류는 기존 오류 누적
보호에 따라 ERROR로 이어질 수 있습니다. 진단이 자동 Recovery나 Torque OFF를 하지는 않습니다.

## Goal Position 시점의 한계

T233 Goal은 **허용 상태에서 조회한 시점의 주소 42 값**입니다. HOME 진행 중 값이나 Fault
직전 값을 사후 복원한 것이 아닙니다. FAULT_HOLD/후속 작업이 Goal을 변경했다면 HOME 당시
목표와 달라질 수 있습니다. 각 필드는 순차 측정이라 하나의 동시 Snapshot이 아닙니다.

T232의 commanded_goal/last_tx_goal은 기존 의미를 유지하고 servo_goal_readback도 계속 null입니다.
T233 결과를 T232 당시의 readback으로 합치지 마세요. Goal=2927의 실제 읽기가 확인되더라도
잔류 오차/진동의 원인을 PID, deadband, 토크 부족 중 하나로 자동 확정하지 않습니다.

## 자동 검증

```bash
python3 tools/st3215_register_diagnostics_check.py
python3 tools/position_tracking_check.py
python3 tools/position_tracking_integration_check.py
python3 tools/home_reference_source_check.py
python3 tools/parking_sequence_check.py
```

새 테스트는 production ST3215 serializer/parser/Parameter FSM/Reader를 가짜 UART에 연결하고,
MotorInterface 진단 함수와 T233 JSON handler의 실제 소스를 추출하여 실행합니다.

- 1/2byte READ, 정확한 wire packet, 허용되지 않은 주소/크기/ID 거부.
- Timeout, 잘못된 ID/길이/CRC/servo error, TX 실패, partial RX.
- Raw 결과 복사본과 다음 요청 간 격리, 모든 22개 raw 읽기, 부분 성공 후 전체 FAILED.
- Parameter/communication BUSY, 비허용 상태 및 HOME/PARK BUSY, DISARMED Torque OFF 미검증 거부 및 접수 후 재검증.
- ARM/HOME/PARK/OFF 대기 시 outstanding READ를 완료한 후 진단 중단; feedback 소유권 중 시작 금지.
- T233 엄격한 JSON 필드, 완료 시각, 저장 조회 무전송, **진단 경로 WRITE 0건**.
- 기존 INIT Verify, ARM Torque Set/Verify, Goal Set/Verify, present-position Verify,
  Torque Limit, EEPROM relock 및 return-level 0/1의 Fake UART 회귀 검사.
- 기존 HOME/PARK 이동/완료/source 회귀와 T232 기록기/formatter/adapter 검사.

실제 UART/서보는 테스트에 사용하지 않습니다. 기존 Set/Verify 회귀의 WRITE도 Fake UART 내부입니다.
GUI 코드를 수정하지 않았으며 기존 GUI/Mock/C++ 연동 단위 테스트도 실행합니다.

## 실기 검증 절차 — NOT TESTED

1. 별도 승인된 안전 절차로 기구를 지지한 DISARMED 상태와 최신 T211 Torque OFF 검증을 확인합니다.
   이 진단을 사용하려고 지지되지 않은 팔의 Torque를 끄거나 FAULT_HOLD를 해제하지 마세요.
2. T233/id14 접수 후 T233만 조회하여 같은 request_seq의 종료를 확인합니다.
3. 버전 bytes와 공식 자료/개별 서보 버전을 대조하고 모든 raw 값·각 측정 시각을 저장합니다.
4. 안전한 정지 상태에서 다른 ID에도 필요 시 반복합니다. PID/Deadband/Goal 설정을 바꾸지 않습니다.
5. UART trace에서 READ만 나가는지, feedback cycle 지터, Task stack high-water를 확인합니다.
6. T232 Fault 기록과 비교하되 서로 다른 시점임을 유지합니다. 이동/고장 유발 시험은 이 절차에 포함하지 않습니다.

## 초기 DISARMED 전용 구현 당시의 빌드/검증 결과

- ESP-IDF 6.1, 새 `/tmp/roarm-t233-build` 전체 빌드 및 최종 변경 재빌드: PASS.
- 앱 이미지 `0x4b080` bytes, 1 MiB 앱 파티션 여유 71%.
- 정적 DRAM 85,558 bytes, 링크 기준 여유 95,178 bytes. 기존 대비 +976 bytes.
- `-fstack-usage`: ProcessRegisterDiagnostics 496 bytes, Reader::Poll 112 bytes,
  BeginRawRead 32 bytes, HandleJsonLine 2880 bytes, CommandTask 560 bytes.
  JSON buffer는 2304 bytes로 제한하고 최대 폭의 메타데이터/오류 응답을 시험했습니다.
  ServoTask 4096 / CommandTask 6144 bytes 할당은 유지합니다. 이 값은 개별 compiler frame이며
  전체 호출 경로/RTOS/libc/interrupt와 실기 high-water를 증명하지 않습니다.
- T233 Raw/Parameter/adapter/JSON 통합 및 WRITE 0건 검사: PASS.
- 기존 HOME reference, Parking 이동/완료 순서, T232 recorder/adapter/formatter: PASS.
- 기존 JointMapper/FK host 검사: PASS. FK round-trip 326, 기존 single-branch unsupported 79.
- 기존 GUI 단위/Mock/Worker/C++ 연동 116개: PASS. GUI 코드는 수정하지 않았습니다.
- 실물 UART, 장착 서보 버전별 주소/값, 100Hz 실제 지터, task high-water, 모터 이동: **NOT TESTED**.
- 플래시, 실제 모터 구동, commit/push 없음.

수정: `main/st3215_parameter_fsm.h/.cpp`, `main/motor_interface.h/.cpp`,
`main/arm_command_interface.cpp`, `main/main.cpp`, `docs/CURRENT_FIRMWARE_COMMANDS.md`.
신규: `main/st3215_register_map.h`, `main/st3215_register_diagnostics.h`,
`main/test_st3215_register_diagnostics.cpp`, `tools/st3215_register_diagnostics_check.py`, 이 문서.


## ARMED / ERROR 접근성 개선

기존 제한은 CommandTask 접수와 ServoTask 실행의 중복 DISARMED+Torque OFF 검사였습니다.
이제 ARMED/ERROR에서도 READ를 허용합니다. HOME/PARK 동안은 제어 cycle 우선으로 BUSY입니다.
기존 JSON 요청과 최상위 응답 구조는 유지하며 values/sampled_us/errors에 다음 READ 항목을
추가했습니다. 제조사 [ST 메모리 표](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)
및 기존 st3215.cpp의 feedback decode(56/69)를 대조했습니다.

| values 필드 | 주소 | 길이 | 해석 |
|---|---:|---:|---|
| present_position | 56 | 2 | SRAM RO, BIT15 방향, raw 그대로 |
| present_current | 69 | 2 | SRAM RO, 드라이버 BIT15 부호, raw 그대로 |
| present_load | 60 | 2 | SRAM RO, BIT10 방향, 출력 duty 비율이며 힘 측정값 아님 |
| present_voltage | 62 | 1 | SRAM RO, 0.1V 단위 raw |
| servo_status | 65 | 1 | SRAM RO, 서보 오류 상태 bitmask raw |

Torque Enable(40/1)과 Goal Position(42/2)은 기존 항목입니다. 2byte는 little endian이며
응답은 unsigned raw 정수로 유지합니다. 실제 하드웨어 버전의 값/해석은 별도 실기 확인이 필요합니다.
현재 batch는 시간차를 두고 읽으므로 여러 필드를 같은 순간의 원자적 Snapshot으로 해석하지 마세요.
servo_status는 응답 packet ERROR byte와 다릅니다. packet 자체가 nonzero error를 보고하면
기존 strict parser가 실패시키며, 그 경우 servo_status를 얻지 못할 수 있습니다.

ERROR에서 실패한 READ 뒤에는 기존 RX_RECOVERY drain을 ServoTask에서 실행하고 2ms drain
완료 후 통신 슬롯만 IDLE로 되돌립니다. 기존 HandleCommunicationFailure는 ERROR에서
즉시 반환하므로 이 진단 전용 정리가 필요합니다. Motor FSM ERROR 및 output inhibit는 유지합니다.
자동 ERROR Recovery/INIT/Torque OFF는 하지 않습니다. 배치 실패 결과도 그대로 보존합니다.
UART flush 실패 시 기존 EnterError 처리를 사용하며 Raw READ를 자동 재전송하지 않습니다.

ID12/13 사용 예 (UART0 JSON):

```json
{"T":233,"id":12}
{"T":233}
```

같은 request_seq의 COMPLETE/FAILED 등 종료를 확인한 뒤 ID13을 별도로 요청합니다.

```json
{"T":233,"id":13}
{"T":233}
```

기존 GUI는 이번 변경 대상이 아니므로 DISARMED 제한 및 기존 표시 항목이 남아 있습니다.
ARMED/ERROR 조회는 직접 UART0 JSON 클라이언트로 수행해야 하며 다른 UART0 클라이언트와
포트를 동시에 열지 않습니다. GUI의 상태 정책을 자동으로 완화하지 않았습니다.

Raw/Set/Verify API 및 WRITE 정책은 그대로입니다. 22개 필드를 위한 JSON buffer만
2304→3072 bytes로 확대했으며 최대 폭의 실패 응답도 host formatter test로 검증합니다.
ARMED에서 진단 READ가 주기 지터/feedback freshness에 미치는 영향은 NOT TESTED입니다.
기존 freshness/timeout/통신 실패 안전 정책은 완화하지 않습니다.

### 접근성 개선 검증 결과

- ESP-IDF 6.1 build/link PASS; 앱 0x4b8c0 bytes, DRAM 86,182 bytes.
- 실제 Raw FSM/serializer/JSON handler + Fake UART: DISARMED/ARMED/ERROR에서
  ID12/13 완료, 추가 raw 값, 상태별 UART/Parameter BUSY, HOME/PARK BUSY,
  ERROR 실패 drain 후 명시적 재요청, 진단 WRITE 0건 PASS.
- 기존 PARK 순서/5 counts, settlement, HOME Shoulder/reference, watchdog,
  T232 recorder/JSON 회귀 PASS. GUI 기존 129 tests PASS (GUI 변경 없음).
- compiler frame: ProcessRegisterDiagnostics 608, HandleJsonLine 3760,
  CommandTask 560 bytes. CommandTask 6144 / ServoTask 4096 할당 유지.
  개별 frame은 호출 경로 전체 또는 실기 stack high-water를 보장하지 않습니다.
- 실기 ID12/13 값, ARMED 제어 지터, ERROR 실제 하드웨어 통신 및 stack high-water:
  **NOT TESTED**. 업로드/모터 구동/commit/push 없음.


## Position Offset / EEPROM Lock read-only extension

T233 keeps the single-ID request and snapshot protocol. Two READs are appended:
31..32 (2 bytes, little-endian) -> `values.position_offset_raw`, and 55 (1 byte)
-> `values.eeprom_lock`. No WRITE, unlock/relock, or calibration command is added.
ID11..17 and existing DISARMED/ARMED/ERROR admission remain unchanged.

`values.position_offset` is derived from the *same* raw sample and timestamp.
The official [ST memory table](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)
defines raw 0..2047 -> 0..2047, 2048..4095 -> 0..-2047,
4096..6143 -> 2048..4095, 6144..8191 -> -2048..-4095.
This is not Present Position/Speed signed encoding. `position_offset_encoding`
is STANDARD, EXTENDED_UNVERIFIED (raw 4096..8191), INVALID_ENCODING (>8191),
or NOT_READ. EXTENDED_UNVERIFIED decodes the documented representation without
claiming support on the installed servo firmware. Raw bits are always retained.
Invalid encoding yields decoded null plus errors.position_offset=INVALID_ENCODING;
COMPLETE/ok refers to successful register reads, not semantic calibration validity.
Read failures yield null, existing TIMEOUT/INVALID_RESPONSE/IO_ERROR codes,
and stop the entire batch. Unattempted fields use NOT_READ. The derived timestamp
and read error mirror position_offset_raw. No missing value is replaced with zero.
Lock is unmodified raw data, including unexpected byte values.

The existing 10ms inter-read yield and 2s batch timeout are unchanged: 22 -> 24
reads, nominally about 22ms extra in the 1ms mocked task (actual latency depends
on UART and scheduler load). No timeout extension or extra UART owner is added.
3072-byte JSON capacity is checked with maximal timestamps and error maps.
The existing GUI parser accepts additional fields, but its fixed diagnostics
rows do not display them; inspect the raw JSON log. GUI files are unchanged.

Example *synthetic* fields: position_offset_raw=2083, position_offset=-35,
eeprom_lock=1, position_offset_encoding=STANDARD. Query one ID with
`{"T":233,"id":14}`, then poll `{"T":233}` and correlate request_seq until a
terminal result. Other IDs use 11..17; do not submit overlapping requests.
No hardware query, calibration, persistence or motor test is implied by host tests.
