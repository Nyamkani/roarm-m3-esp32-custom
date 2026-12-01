# RoArm-M3 Controlled / Protective Stop 설계 초안

**미구현 설계이며 현재 펌웨어 명령이 아닙니다. 안전 인증이나 물리 정지 보장이 아닙니다.**
이번 변경은 GUI만 수정합니다. 범용 STOP과 HOME Hold Abort 버튼은 비활성입니다.
구현 전 기계·전기·서보 특성 검토 및 별도 펌웨어 검증이 필요합니다.

## 소스 기준과 기존 명령

분석 기준: `main/motor_interface.{h,cpp}`, `main/arm_command_interface.cpp`,
`main/main.cpp`, `docs/CURRENT_FIRMWARE_COMMANDS.md`, `docs/MOTION_STOP_FSM_DESIGN.md`.
기존 설계 문서는 Phase 1 PARK 중심의 단계적 계획입니다. 현재 소스에는 HOMING,
FAULT_HOLD, T228 등이 추가되어 있어 구현 사실은 현재 소스를 우선합니다.

| 기존 명령 | 실제 소스 동작 | 범용 Stop과의 차이 |
|---|---|---|
| T0 | ArmCommandInterface::RequestStop → target 상태 폐기 → RequestServoOff | 비동기 no-park OFF 요청. 즉시 전원 차단/감속/물리 정지 아님 |
| T215 cmd=0 | POSITION/torque-write gate, ARMED/ARMING/BOOT_RECOVERY에서 RequestStop | 명시적 낙하 위험 명령. PARK/HOME 등 모든 상태에서 허용되지 않음 |
| T210 cmd=0 | POSITION에서는 ARMED 및 vendor park gate 후 RequestServoPark | 목표 PARK 위치로 움직인 후 OFF. 현재 위치 정지가 아님; PWM 분기는 RequestStop |
| T228 cmd=1 | RequestHomeHoldAbort: POSITION/HOME compile gate, HOMING, pending NONE의 CAS | 제한적 HOME abort 요청. 수락과 FAULT_HOLD 성공은 별개 |

T228 실행 시 StateHoming은 TryEnterHomeFaultHoldFromSnapshot(true)를 시도합니다.
명시적 abort 경로는 comm_state IDLE을 요구합니다. 내부 TryEnterHomeFaultHold는
HOME_SAFE_FAULT_HOLD/position-output gate, HOMING, comm IDLE/PROCESS,
home_busy=false, park_busy=false, ID13 last-verified ON, 7개 유효 피드백(30 ms),
raw 범위 및 shoulder coupling을 검사합니다. 허용되면 현재 raw 목표를 저장하고
HOME/INTERRUPTED, FAULT_HOLD로 전환합니다. 아직 실제 안정 상태가 보장된 것은 아닙니다.
Parameter busy 또는 ID13 불확실/비활성은 ERROR가 될 수 있고, 진행 중 통신은 완료를
기다릴 수 있습니다. T211/T229는 parameter busy 전체와 live ID13 torque를 원자적으로
제공하지 않습니다. 따라서 이번 GUI는 T228을 allowlist에 추가하지 않습니다.

현재 StateFaultHold는 피드백/통신을 계속 처리하지만 ERROR는 output_inhibit를 설정하고
Snapshot을 무효화합니다. **output_inhibit/ERROR는 서보에 이미 저장된 목표의 취소나
토크 OFF 증거가 아닙니다.** StateDisarming의 검증된 OFF와 구별해야 합니다.

## 의도하는 의미와 소유권

- Controlled Stop: 새로운 motion 목표를 차단하고, 검증된 감속/정지 후 현재 위치 유지.
- Protective Stop: 이상 원인을 latch하고 같은 신뢰 조건이 있을 때만 감속/hold 수행.
  자동 resume 없음. 신뢰 조건이 없으면 STOP_UNVERIFIED/FAILED로 보고합니다.
- 범용 Stop은 ServoTask 안의 명시적 FSM으로 구현합니다. GUI 또는 JSON task가 UART1에
  직접 접근하지 않습니다. 통신 소유자는 기존 ServoTask/Parameter FSM 하나입니다.
- 현재 ST3215 목표 실행 중 감속/목표 교체가 어떤 가속도·충격을 만드는지는 미검증입니다.
  현재 위치를 단순 재전송하는 것을 controlled deceleration으로 주장하지 않습니다.
  하드웨어 능력과 모드별 정지 프로파일을 확인하기 전 관련 gate는 비활성으로 둡니다.

## 상태별 요청 처리 (A)

| Servo 상태 | 제안 처리 |
|---|---|
| ARMED | 새 목표/trajectory 차단. 7개 torque·mode·feedback 검증 후 감속/hold; 이미 정지해도 확인 필요 |
| PARKING | park stage 진행 latch 차단, 진행 중 UART 트랜잭션 종료 후 torque map 재검사; ID13 OFF 분기 필수 |
| HOMING | home stage 진행 차단; phase/ID13/parameter 상태를 같은 ServoTask에서 캡처; T228 성공을 일반화하지 않음 |
| FAULT_HOLD | 기존 fault latch 유지. hold 신뢰성과 실제 안정 여부 재검사; fault를 지우거나 자동 resume하지 않음 |
| ARMING | 추가 torque ON 단계 차단; 진행 중 write/verify 완료 후 실제 ON/OFF map 획득; 불완전한 torque map으로 hold 금지 |
| DISARMING | 이미 송신한 OFF를 취소했다고 가정하지 않음. 현재 트랜잭션과 해제 진행 상태를 보고; 자동 재-ARM 금지 |
| ERROR | 오류 원인/통신/torque가 불확실하면 운동 명령을 발행하지 않음. 정지 미검증 반환; 자동 Recovery 금지 |
| DISARMED | 토크 OFF가 확인되어도 중력 이동 가능. OFF 상태를 보고하되 위치 정지와 별도 판정 |
| INIT/BOOT_RECOVERY | 초기 진단/부분 torque 상태를 유지하며 불확실 분기로 처리; stop을 이유로 ARM하거나 release하지 않음 |

## Torque 및 Shoulder 상태 (B, C)

- 전 모터 torque ON이 검증되고 통신/모드/feedback이 신뢰 가능할 때만 7축 hold 후보입니다.
- 전 모터 OFF이면 자동 ON/hold를 하지 않습니다. 토크 OFF와 실제 정지는 다른 상태입니다.
- 혼합 또는 unknown torque map은 즉시 제어 유효성을 잃은 것으로 기록합니다.
- ID13 OFF의 passive shoulder 구간에서는 ID12/13 공동 구동을 일반 7축 명령으로
  처리하지 않습니다. ID13 자동 ON이나 두 축 동시 hold를 기본 동작으로 삼지 않습니다.
- ID12가 하중을 안정적으로 지탱하는 조건, passive ID13의 움직임, coupling/목표 재설정,
  재활성화 충격을 실기 검증한 별도 shoulder stop 절차가 필요합니다. 검증 전에는
  해당 구간의 controlled hold 미지원 → 정지 미검증/fault latch로 보고합니다.
- Torque OFF는 Stop의 기본 fallback이 아닙니다. 낙하 위험과 기계적 지지/브레이크를
  고려한 별도 승인 정책 없이는 실행하지 않습니다.

## 제안 Stop FSM 및 UART 소유권 (D, E, F)

`IDLE → REQUEST_LATCHED → DRAIN_TRANSACTION → ASSESS → DECELERATE/HOLD_REQUESTED
→ VERIFY_STOP → STOPPED_LATCHED`

모든 단계에서 `STOP_UNVERIFIED/FAILED` 전이가 가능하며 자동 재시작하지 않습니다.

1. 요청 ID/원인/발생 상태를 latch하고 즉시 새 위치 목표와 stage 진행을 차단합니다.
2. 이미 wire에 나간 Parameter/feedback 트랜잭션은 강제 flush하거나 다른 명령으로
   끼어들지 않습니다. 해당 트랜잭션을 완료/timeout까지 단일 소유자로 처리합니다.
3. Parameter BUSY의 bounded deadline은 실제 최악 응답시간 측정 후 정합니다.
   만료 시 STOPPED를 선언하지 않습니다. UART BUSY 대기 지연 자체도 상태에 노출합니다.
4. 마지막 command와 새 feedback/torque/mode를 같은 epoch로 평가합니다. 재시작 시
   과거 trajectory 또는 HOME/PARK 목표를 재생하지 않습니다.
5. 검증된 감속 프로파일만 사용하고 충분한 조건이 있으면 새 현재 위치 목표로 hold합니다.
   out-of-range raw를 자동 clip해 유효한 hold 목표로 만들지 않습니다.

우선순위: 독립 하드웨어 안전 동작 → 펌웨어 protective stop latch → controlled stop
→ 기존 동작 전이/새 MOVE/PARK/HOME → 진단 조회. 다만 UART는 현재 트랜잭션의
소유권을 보존합니다. Stop 요청은 기존 단일 servo_request.store로 덮어써 잃지 않도록
별도 우선순위 latch/sequence를 둡니다. 중복 request_id는 idempotent하게 같은 결과를
반환합니다. Stop 진행 중 새 동작은 명시적으로 BUSY_STOP으로 거절합니다.

## 신뢰 상실과 완료/실패 기준 (G, H, I)

- feedback age 초과, 누락, torque/mode 미검증, coupling 위반, UART timeout이면
  새로운 hold를 임의로 발행하지 않습니다. 원인/마지막 검증 시각을 latch합니다.
- 기존 output_inhibit가 서보의 내장 목표 실행을 정지시켰다고 가정하지 않습니다.
  UART가 끊기면 GUI에도 UNKNOWN/STOP_UNVERIFIED를 보고해야 합니다.
- STOPPED는 ACK 또는 명령 write 완료가 아닙니다. 검증된 연속 피드백 window에서
  속도·위치 변화·추종 오차·coupling·mode·torque 조건을 모두 만족해야 합니다.
  window 길이/속도/오차 한계는 실물 계측으로 정하며 임의 수치를 안전 한계로 쓰지 않습니다.
- torque_off_verified는 별도 값입니다. stopped_verified와 독립적으로 보고합니다.
- FAULT_HOLD 진입은 신뢰 가능한 목표 캡처/명령 경로/ID13 조건이 있을 때만 허용하고,
  HOLD_REQUESTED와 HOLD_STABLE을 구분합니다. 제어 신뢰성을 잃으면 ERROR 및
  STOP_UNVERIFIED/FAILED로 귀결하며 자동 torque OFF로 대체하지 않습니다.
- 기존 fault 원인과 Stop 실패 원인을 둘 다 보존합니다. 기존 ERROR를 Stop 성공으로
  덮거나, 연결 재개를 Stop 완료로 처리하지 않습니다.
- resume/reset은 별도 승인과 fresh 상태 검증을 요구합니다. protective stop의 자동
  resume, 자동 homing, 자동 recovery, 이전 목표 재전송은 금지합니다.

## JSON 프로토콜 초안 (J) — 현재 전송 불가

아래 `type` 기반 예시는 **미구현 스키마**이며 현재 UART parser/allowlist가 지원하지
않습니다. 새 T 번호는 배정하지 않았습니다. 숫자 확정·프로토콜 버전 합의 후 별도 구현합니다.

```json
{"type":"stop.request","protocol_version":"draft","request_id":"host-unique-id","mode":"CONTROLLED","reason":"operator"}
```

```json
{"type":"stop.ack","request_id":"host-unique-id","accepted":true,"stop_id":"device-sequence","device_epoch":"boot-id"}
```

```json
{"type":"stop.status.query","stop_id":"device-sequence"}
```

```json
{"type":"stop.status","stop_id":"device-sequence","device_epoch":"boot-id","phase":"VERIFY_STOP","result":"RUNNING","stopped_verified":false,"torque_off_verified":false,"torque_map_valid":false,"id13_state":"UNKNOWN","parameter_busy":false,"feedback_age_us":null,"source_operation":"HOME","source_phase":null,"failure_reason":null}
```

terminal result는 STOPPED/FAILED/UNKNOWN/REJECTED를 구별합니다. 명시적 rejected에는
unsupported phase/ID13 unverified/UART busy deadline/feedback unavailable 같은 이유를
제공합니다. 요청 접수와 물리 효과를 분리하고 명령·상태 조회에 동일 stop_id와 device_epoch를
사용합니다. 일부 효과 후 통신이 끊기면 REJECTED가 아닌 UNKNOWN으로 보고합니다.
상태 조회에 last transition time, target captured 여부, 검증 window 및 fault provenance를
추가해 지연 응답/부팅/중복 요청을 식별해야 합니다.

## 하드웨어 E-Stop 및 검증 계획

GUI·USB·UART·ESP32 task가 동작하지 않아도 정지가 필요한 상황에는 **별도의 독립적인
하드웨어 E-Stop**이 필요합니다. 현재 GUI는 설치/배선/안전 등급을 확인할 수 없습니다.
전원 차단만으로 중력 낙하가 안전해지는 것은 아니므로 지지/브레이크·에너지 격리·복귀
인터록을 기계/전기 설계와 함께 검증해야 합니다. GUI Stop은 이를 대체하지 않습니다.

펌웨어 구현 전 검증: 모든 Servo 상태, ID13 ON/OFF/UNKNOWN, 각 parameter transaction
중 요청, stale/누락/coupling 오류, UART 단절, 중복/지연 요청, 부팅 epoch 변경, 최대 응답
지연, goal 교체 시 실제 감속/충격, 실패 시 물리 에너지 상태, explicit reset/resume.
현재 검증은 소스 분석과 GUI/FakeSerial 테스트뿐이며 위 Stop 물리 동작은 미실시입니다.
