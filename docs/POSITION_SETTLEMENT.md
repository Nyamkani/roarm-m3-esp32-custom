# Position arrival / settlement

> **Documentation scope — v0.2.3 (2026-12-02):** The opening 3-count/±15/10-cycle discussion describes an earlier stage. The current HOME/PARK path has 5-count goal increments (with a common-progress dual-Shoulder PARK path), and completion requires successful final TX, fresh distinct feedback, position ±10, speed ±50, span ≤2 counts for 200ms. See [current firmware commands](CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](README.md). Historical details below are retained for traceability.

## 확인된 이전 경로

`CommProcess()`는 HOME/PARK의 이전 commanded goal에서 최대 3 counts씩 목표를
생성하고 `cycle_command_`에 복사합니다. 피드백은 이 생성/전송보다 먼저 수집됩니다.
`SendSyncPosition()` → `SendRequest()`는 전체 packet write와 `uart_wait_tx_done()`
성공을 반환하지만, 이전 HOME/PARK `CommComplete()` 완료 카운터는 이 전송 결과 및
전송 목표를 검사하지 않았습니다. HOME은 final goal ±10, PARK는 ±15, 속도 ±50을
만족하는 10개 cycle만 관찰하면 단계 FSM이 전환했습니다.

따라서 feedback이 command보다 앞서 허용 범위에 들어온 경우, ramp가 아직 final goal에
도달하지 않았어도 카운터가 증가할 수 있었습니다. 같은 cycle의 pre-TX feedback도
포함되었으며 실제 시간/위치 변화폭 조건은 없었습니다. 이는 소스에서 확인한 허용 경로이며
이번 작업에서 실물 조기 완료를 재현한 것은 아닙니다.

일반 POSITION 모드는 현재 hold_command_를 전송하며 범용 MOVE 완료 FSM이 없습니다.
기존 in-place HOLD 진단(CAPTURED/WRITE_SENT/FEEDBACK_STABLE)에 공통 판정을 적용했고,
새 명령이나 완료 프로토콜은 추가하지 않았습니다. FAULT_HOLD 보호 판정은 변경하지 않습니다.

## 공통 구성요소

`main/position_settlement.h`의 고정 크기 `Observer`:

- POSITION_TOLERANCE = 10 counts (기존 PARK ±15에서 공통 ±10으로 강화)
- SETTLE_VELOCITY_LIMIT = 50 raw
- SETTLE_POSITION_DELTA = 2 counts
- SETTLE_DURATION_US = 200000 (200ms)

HOME/PARK/일반 HOLD 진단이 `EvaluatePositionSettlement()`를 공유합니다.
기구 한계, ID13 passive reference ±20, Shoulder coupling/corridor, 별도 Shoulder
Torque 복원 전 대기, Fault Hold 기준은 목적이 다르므로 합치지 않았습니다.

## TX와 feedback의 관계

실제로 직렬화된 ID에 대해서만 `SendRequest()`의 반환값과 같은 TX 완료 시각을 기록합니다.
전송 실패는 해당 TX 증거와 관찰 구간을 무효화합니다. 전체 write + UART TX 완료 성공은
서보 내부 Goal 레지스터 반영/수신 ACK의 증명이 아닙니다. 추가 READ는 없습니다.
ID14 T232 `last_tx_goal`, `tx_status`, `tx_timestamp_us`와 동일한 성공 경로/시각을 사용합니다.

각 선택 서보에 대해 final goal == commanded goal == 성공한 TX goal을 요구합니다.
동일 goal 반복 송신은 최초 성공 시각을 유지하여 매 주기 관찰 시작이 뒤로 밀리지 않습니다.
operation/stage 변경과 새 HOLD capture는 TX 이력까지 초기화합니다.
따라서 과거 run/stage 전송은 다음 단계의 완료 근거가 되지 않습니다.

모든 선택 서보의 피드백은 최초 final TX 완료 **이후**여야 합니다.
기존 전체 7개 유효성/30ms freshness 검사를 유지하며, 선택 서보마다 서로 다른 새
feedback timestamp가 들어왔을 때만 관찰합니다. 같은 샘플 반복은 시간을 증가시키거나
완료를 재승인하지 않습니다. 시간 역행/오래된 피드백/30ms 초과 관찰 공백은 구간을 초기화합니다.

각 서보의 관찰 구간 전체 min/max 위치 차이가 2 counts 이하이고, final error ±10,
속도 ±50이 연속 200ms 유지되어야 합니다. 시간은 host tick/cycle 수가 아니라 각 feedback의
실제 timestamp 차이로 계산합니다. 조건 위반이나 목표 변경은 모든 대상의 구간을 초기화합니다.
최종 단계 FSM 소비 시에도 feedback freshness를 다시 확인합니다.

`home_stable_count_` / `park_stable_count_`와 T232 stable_count는 연속 적격 새 샘플 수
(255 포화)로 남습니다. 완료 판단은 더 이상 count >= 10에 의존하지 않습니다.
T211/T221/T222/T229/T232/T233 필드/명령은 변경하지 않았습니다.

## 실패와 실시간 제약

목표 밖 정체/진동은 완료되지 않습니다. HOME 90초 이동 단계/480초 전체 및 기존
parameter/shoulder 대기 watchdog, PARK 15초 watchdog은 그대로입니다.
HOME timeout의 검증된 FAULT_HOLD 시도/불가 시 ERROR, PARK timeout ERROR 경로도 그대로입니다.
추가 UART, 동적 메모리, 파일 I/O, 제어 주기 로그는 없습니다. O(7) 정수 계산과 고정 배열만 사용합니다.
T233 BUSY 처리, PID/Deadband/속도/가속도/Torque/ID13 정책은 변경하지 않았습니다.

## 하드웨어 없는 검증

- `python3 tools/position_settlement_check.py`: final TX 전/실패, pre-TX feedback,
  반복 TX, 반복 feedback, 200ms 경계, drift/속도/정체, 목표 변경, 복수 서보 조건.
- `python3 tools/position_settlement_integration_check.py`: production SendSyncPosition를
  Fake UART 결과와 실행하여 실제 ID14 wire goal/T232 시각 일치 및 ID13 제외 확인.
  production HOME/PARK watchdog 구문을 mock clock과 실행하여 기존 안전 분기 확인.
- `python3 tools/parking_sequence_check.py`: 실제 stage selector/공통 증가량 생성/공통 완료 adapter 실행.
- `python3 tools/position_tracking_integration_check.py`: 실제 HOME 완료 adapter 및 recorder 경로 실행.
- 기존 HOME reference/Shoulder source 검사, T232/T233 host 검사, JointMapper/FK 검사.

실제 팔의 진동/settle 시간, Parking 공통 ±10 충족 여부, watchdog 내 완료,
UART TX 직후 서보 반응, task stack high-water와 실행 시간은 **NOT TESTED**입니다.
빌드 성공과 mock 검사는 물리 정확도/안전성 검증을 대신하지 않습니다.
업로드, 모터 구동, commit/push는 수행하지 않습니다.

## 이번 변경의 검증 결과

- ESP-IDF 6.1 새 build directory 전체 빌드 및 최종 재빌드 PASS.
- 앱 0x4b660 bytes, 파티션 여유 71%; DRAM 85,942 bytes (기존 대비 +384 bytes).
- 공통 Observer host tests / 실제 TX·watchdog adapter tests PASS.
- HOME reference / Parking stage / T232 recorder·integration / T233 READ-only tests PASS.
- JointMapper host PASS; FK round-trip 326 PASS, 기존 single-branch unsupported 79.
- 기존 GUI 전체 단위/Worker/C++ 연동 129 tests PASS. GUI 미커밋 변경은 유지하고 추가 수정하지 않음.
- 기존 T232 source-order 검사에서 제거된 변수명 검색을 새 Count() 경로로 갱신했으며,
  completion 평가 후 기록 순서 검증을 유지함.
- 실기, 업로드, 모터 구동, task high-water/실제 주기 측정: NOT TESTED.

후속 순서/증분 시험: 현재 공통 증분은 `HOME_PARK_STEP_COUNTS=5`입니다.
위의 3 counts는 안정화 변경 당시의 이전 동작 설명입니다.
현재 PARK 순서와 HOME 선행 이동 미확정 사항은 `HOME_PARK_SEQUENCE_TRIAL.md`를 참조하세요.
