# HOME/PARK 순서 및 5 counts 시험 준비

> **Documentation scope — v0.2.3 (2026-12-02):** Historical sequence/ramp trial. The earlier PARK ID13 Torque OFF/restore and ID13=-1 descriptions are obsolete. Current PARK drives ID11+ID12+ID13 together, then ID15→ID16→ID17→ID14, with dual Shoulder targets 1023/3071. HOME still has its distinct passive-ID13 alignment. For currently applicable commands and limits, use [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](README.md). Historical sections below are retained for traceability.

## 적용 범위

이 변경은 firmware의 PARK stage selector와 HOME/PARK 공통 ramp 증분만 변경합니다.
실제 모터 구동, 업로드, commit/push는 수행하지 않았습니다. PID/Deadband 변경이나
진동 원인 확정은 없습니다. 기존 GUI 미커밋 변경은 보존합니다.

관절 매핑: ID11 Base yaw, ID12/13 공동 Shoulder pitch, ID14 Elbow,
ID15 Wrist pitch, ID16 Wrist roll, ID17 Gripper. 매핑은 변경하지 않았습니다.

## PARK

아래 단독 Shoulder 정책은 이전 순서 시험 기록입니다. 현재 듀얼 구동 정책과
ID13 목표 3071은 [PARK_DUAL_SHOULDER.md](PARK_DUAL_SHOULDER.md)를 참조하세요.

이전: ID13 Torque OFF 검증 → stage 0 ID11+12 → 1 ID14 → 2 ID15 → 3 ID16 → 4 ID17
→ ID13 현재 위치 Goal 설정/Goal 및 Present 검증/Torque ON 복구 → DISARMING 및 Torque OFF 검증.

변경: 동일 준비 → stage 0 ID11+12 → **1 ID15 → 2 ID16 → 3 ID17 → 4 ID14**
→ 동일 ID13 복구/DISARMING.

각 단계는 최종 Goal UART TX 성공, 새로운 유효 feedback, ±10 counts / ±50 raw 속도 /
관찰 위치 변화폭 ≤2 counts / 연속 200ms를 모두 만족해야 넘어갑니다.
단계 전환의 ResetPositionSettlement()를 유지하여 TX 증거/관찰 시간을 재사용하지 않습니다.
ID14 이전의 ID15/16/17 목표 전송과 안정화는 순서상 완료되어야 합니다.
앞선 단계 완료 후 해당 관절의 상태를 계속 안정화 검사하는 새로운 안전 기능은 추가하지 않았습니다.
수동 외력/기구 변형/마찰까지 이 순서만으로 방지할 수는 없습니다.

PARK_GOALS는 [2047,1023,-1,3024,2047,2047,2047] 그대로입니다.
ID13=-1은 passive 구간에 구동 목표를 생성하지 않는다는 뜻입니다.
PARK 전체 Watchdog 15초와 추종 오차 160 counts 제한도 그대로입니다.

## HOME ID14 선행 이동: 미확정 / 비활성

현재 로컬 코드에는 기구적으로 검증된 ID14 간섭 회피 목표가 없습니다.
PARK 진입 시 전체 feedback의 position을 park_command_에 복사하므로,
ID14가 자기 stage에 들어가기 전 command는 **매 실행의 진입 위치**입니다.
실제 위치는 움직임/하중에 따라 다를 수 있으며 고정된 clearance 상수가 아닙니다.
T232 ID14 기록의 present_position / commanded_goal / phase / stage로 당시 값을 조사할 수 있으나,
현재 작업 트리에는 그 값의 기구적 안전성을 증명할 실행 기록이 없습니다.
HOME 최종 ID14=2927 또는 과거 관찰 ID14=2942를 clearance 목표로 대신 사용하지 않았습니다.

따라서 새 phase나 임의 목표를 추가하지 않았고 HOME 선행 이동은 실행되지 않습니다.
**기존 FULL HOME 흐름은 유지되므로 새로운 간섭 회피가 적용된 HOME이라고 간주하면 안 됩니다.**
현재 FULL 흐름: PREPARE(PARK 시작 검증) → ID11 → ID13 Torque OFF → ID12 →
Shoulder 대기/ID13 Goal·Present 검증/Torque ON → ID14 → ID15 → ID16 → ID17 → 최종 Reference 검증.
BASE_ONLY는 ID11 이후 완료합니다.
HOME_GOALS [2043,1703,-1,2927,1549,2048,2046]과 최종 7서보 Reference는 변경하지 않았습니다.

필요한 입력: PARK에서 ID14 하강 직전의 실제 T232/T221 위치와 당시 전체 관절 자세,
그 위치로 PARK 자세에서 ID14를 먼저 움직이는 전체 경로의 기구적 간섭/하중 안전성 확인.
단일 encoder 값만으로는 안전한 경로를 확정할 수 없습니다.
확인 후 명명된 목표/phase를 추가하고 ID13 ON 상태, TX/settle, watchdog 및 진행 코드 검증이 필요합니다.

## 공통 증분

`main/motor_interface.h`: `HOME_PARK_STEP_COUNTS = 5` (기존 PARK_STEP_COUNTS=3 대체).
HOME/PARK 두 ramp에서만 동일 상수를 사용합니다. 목표 잔여량이 5 미만이면 잔여량만 적용합니다.
`PARK_GOAL_PERIOD_US=10000`은 유지합니다. 이론상 명령 변화율 상한은 300→500 counts/s이며,
실제 갱신 빈도는 기존 통신 사이클에 의존합니다. 실제 모터 속도 보장은 아닙니다.
일반 POSITION hold_command_ 경로는 이 ramp를 사용하지 않아 변경하지 않았습니다.
HOME 이동 stage 90초/전체 480초, Parameter/Shoulder watchdog, 결합/corridor/물리 제한,
FAULT_HOLD/ERROR, UART 소유권과 통신 주기는 유지합니다.

## 기록 및 테스트

T229 HOME phase/stage 코드는 그대로입니다. 새 HOME stage가 없으므로 watchdog reset 및
T232 HOME phase 9/stage 0=ID14 의미도 그대로입니다. T232 PARK stage 4가 이제 ID14입니다.
프로토콜 필드는 그대로이며 이전 firmware 기록은 이전 stage 매핑으로 해석해야 합니다.

- production PARK selector/ramp/completion adapter 실행: 새 순서, ID14 앞 단계 목표 유지,
  ID15/16/17 최종 목표 후 ID14 변경, ±5 및 잔여량 처리 PASS.
- production HOME ramp: ±5/잔여량, 비대상 관절 및 ID13 목표 불변 PASS.
- 공통 위치 안정화 / 실제 TX·T232 timestamp 일치 / HOME·PARK watchdog mock PASS.
- HOME reference/Shoulder source, T232 recorder/adapter/JSON, T233 READ-only 회귀 PASS.
- ESP-IDF 6.1 전체 application build/link PASS (업로드 없음).
- HOME 신규 ID14 선행/ID13 ON 유지/선행 안정화 전 Shoulder 차단: 목표 미확정으로 **NOT TESTED / 미구현**.
- 실제 접촉 방지, 진동 개선, 5 counts에서 추종 오차 및 Watchdog 여유: **NOT TESTED**.

5 counts는 시험값이며 진동 개선을 보장하지 않습니다. 명령 변화율 증가로 추종 오차/진동이
커질 수 있고, PARK 후반 하강 시 접촉 가능성도 실기 확인이 필요합니다.
