# RoArm-M3 ESP32 Custom Firmware

[![Status](https://img.shields.io/badge/status-in_development-orange)](#development-status)

Waveshare **RoArm-M3**의 ESP32 제어 보드에서 동작하는 독립적인 **ESP-IDF / C++ 로봇팔 펌웨어** 개발 프로젝트입니다.

제조사 펌웨어 대신 직접 작성한 코드로 **6개 관절(7개 물리 서보)의 피드백 수집, 동기 출력, 제어 주기 및 오류 대응**을 관리하는 것이 목적입니다. 최종적으로는 Physical AI 시스템에서 로봇팔의 저수준 제어 인터페이스로 사용합니다.

## Demonstration — v0.2.3 (HOME / PARK)

The following clips preserve the **full recorded sequence**, not just selected highlights. Both are from the supervised v0.2.3 bench setup. The physical motion and GUI display are test evidence, not a safety certification or a demonstration of general T102/T1041 MOVE.

### Real hardware — full HOME/PARK sequence (~29 s)

![RoArm-M3 v0.2.3 physical HOME/PARK demonstration](docs/media/roarm_m3_demo.gif)

### Test GUI — operation states and 3D arm (~37 s)

![RoArm-M3 v0.2.3 test GUI demonstration](docs/media/roarm_m3_screen_demo.gif)

The test GUI displays the servo/operation state and raw-encoder-derived 3D pose; that visualization is not a mechanically calibrated IK/FK accuracy test. General POSITION MOVE was disabled in this v0.2.3 demonstration; it was subsequently tested via CLI in v0.2.4. See the [current firmware command reference](docs/CURRENT_FIRMWARE_COMMANDS.md) for actual controller behavior and limitations.

## Current development status — v0.2.4 (2026-12-06)

**Authoritative source:** [v0.2.4 commit `c5bf014`](https://github.com/Nyamkani/roarm-m3-esp32-custom/commit/c5bf01468871156720ce172cce19bac4957d4303). See [current commands](docs/CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](docs/README.md). The following v0.2.3 and earlier sections are historical snapshots and do not describe the latest flags or T102/T241 test status.

- **Reported bench PASS:** supervised PARK/FULL HOME; T102 Base motion; T241 STOP while moving to `STOPPED_HOLD`; a *different* T102 target resumed motion to `SETTLED`. ID11 feedback was 2044 → 1970 → 1953 counts. The test speed was 10 counts/s. This verifies neither high-speed stopping nor hardware emergency stop.
- **Committed development defaults (ON):** `MOTOR_CALIBRATION_TEST_BYPASS=1`, `MOTOR_POSITION_MOVE_OUTPUT_ENABLE=1`, `MOTOR_POSITION_STOP_OUTPUT_ENABLE=1`. These flags do not establish mechanical calibration, safe operating limits or production readiness; the trial reported `calibration_valid=false` even while `application_ready=true`.
- **Protocol:** T102 accepts six joint angles in radians. T240 configures 10–300 counts/s only while DISARMED. T241 performs a software deceleration/HOLD stop, **not E-stop**; STOPPED_HOLD retains torque. Replaying the exact interrupted T102 goal may be rejected; the observed resume used a different target. T1041 Cartesian execution remains unavailable.
- **Remaining work:** full mechanical calibration/NVS registration, broader load/speed/stop validation, KCF integration, and GUI general write-command enablement. The existing GUI POSITION panel is not yet validated on hardware for the CLI-tested flow.

## Historical v0.2.3 record (preserved)

## Current supervised bench status — v0.2.3 (2026-12-02)

> Current firmware source baseline: [`667f7cd`](https://github.com/Nyamkani/roarm-m3-esp32-custom/commit/667f7cd1c64f649bdef8a28c2a1fdba5a85adb39), branch `feature/homing-fsm-gated`. The **authoritative current protocol** is [docs/CURRENT_FIRMWARE_COMMANDS.md](docs/CURRENT_FIRMWARE_COMMANDS.md). Sections below are retained as historical development records; their earlier ID13 PARK, build gates, 3-count ramps and ±15 settle policy are not live settings.

- **PARK:** both Shoulder servos ID12/13 Torque ON and synchronized in the same POSITION SYNC_WRITE. Stage order **ID11+12+13 → ID15 → ID16 → ID17 → ID14**; actual goals for IDs 11..17 are `[2047,1023,3071,3024,2047,2047,2047]`.
- **v0.2.3 Shoulder PARK:** initial `abs(ID12+ID13-4094) ≤ 12` and direction/travel admission checks. First packet holds both actual encoder positions, then common-progress interpolation to 1023/3071; ≤5 counts per servo per eligible update. Running coupling limit ±64, servo tracking limit ±160, PARK watchdog 15s.
- **HOME:** existing supervised BASE_ONLY/FULL HOME FSM remains, with passive ID13 during the independent Shoulder alignment stage. HOME/PARK are not calibration procedures.
- **Final settlement:** successful final-goal UART TX, fresh distinct feedback, ±10 counts, raw velocity ±50, position span ≤2 counts and 200ms continuous stable observation.
- **Operator-reported physical checks:** about 5 low-Shoulder PARK runs (~ID12=980), 5 high-angle PARK runs (~ID12=3126/ID13=978) after the path update, and about 10 additional HOME/PARK runs without reported errors. First ~20-minute test session and resumed testing about 1 hour later were normal. Counts may overlap and do not prove long-duration endurance.
- **Observation:** shaking near full extension and at target arrival; mechanical/control contribution not yet isolated.
- **Diagnostics:** T232 tracking history, T233 read-only servo registers in permitted DISARMED/ARMED/ERROR conditions, HOME/PARK BUSY; existing GUI retained.
- **General MOVE:** T102 (joint angles rad), T1041 (Cartesian xyz mm, orientation rad), IK/FK, JointMapper, snapshots and ST3215 SYNC_WRITE exist, but generic MOVE is intentionally **blocked** pending initialized/calibration authorization and safe target-execution policy.
- **Responsibility split:** upper KCF will own path, trajectory and Follower; ESP32 will accept validated targets, actuate servo position and report feedback. KCF integration is not yet implemented.
- **T214 warning:** legacy read-only PARK preview reports ID13=null/ID14=3071, unlike actual physical PARK. Do not treat T214 as authoritative.

**Documents:** [docs index](docs/README.md) · [current commands](docs/CURRENT_FIRMWARE_COMMANDS.md) · [dual PARK path](docs/PARK_DUAL_SHOULDER.md) · [T232](docs/POSITION_TRACKING_DIAGNOSTICS.md) · [T233](docs/ST3215_REGISTER_DIAGNOSTICS.md) · [development history](update.md).

**Historical README sections begin below.** Retained for traceability, not as current operation instructions.

## Target

- **Robot arm:** Waveshare RoArm-M3
- **Controller:** RoArm-M3 내장 ESP32 보드 (ESP32-WROOM-32 기반)
- **Actuators:** Feetech ST3215 계열 시리얼 서보 7개 (독립 관절 6축; Shoulder 구동/종동 2개)
- **Servo bus:** Half-duplex UART, 1 Mbps, 8N1 (현재 프로젝트 설정)
- **Firmware:** ESP-IDF v6.1, C++ / FreeRTOS
- **Build system:** ESP-IDF / CMake

서보 ID, 통신 설정 및 레지스터 동작은 실물 하드웨어에서 검증할 예정입니다.

## Development Goals

1. 제조사 제어 기능을 참고하여 독립 펌웨어로 로봇팔 구동 기반을 구현합니다.
2. 7개 서보를 일정 주기로 읽고 제어하며, **Read All → Compute All → Commit All** 형태의 다축 동기 제어를 목표로 합니다.
3. ST3215 내부 위치 제어에 전적으로 의존하지 않고, ESP32에서 피드백 기반 **외부 PID 및 관절 제어**를 구현할 계획입니다. PWM 직접 제어 모드의 실제 지원 범위는 검증이 필요합니다.
4. 통신 지연, 제어 주기, 다축 동기화, 오류 처리 및 정지 동작을 측정·개선합니다.
5. 초기 개발 목표는 제조사 펌웨어와 비교 가능한 기본 제어 기능과 응답성을 확보하는 것입니다. 성능 비교 목표(약 80%)는 개발 지향점이며, 달성 여부는 아직 검증되지 않았습니다.

## Physical AI Integration Plan

이 저장소의 ESP32 펌웨어는 **AI 추론 자체보다 로봇팔의 저수준 제어와 안전 처리**에 집중합니다.

```text
사용자: 작업 목표 지정 / 운용 승인 / 중지 판단
                 │
                 ▼
상위 Physical AI (향후 VLA/VLM 기반 인식·행동 판단)
                 │  목표 동작 / 관절 또는 동작 명령
                 ▼
Orange Pi 5+ / KCF 기반 애플리케이션 (계획)
  - 주행·로봇팔 Controller, Pre-Grasp/Grasp, Motion Planning
                 │  X/Y/Z/T/R/G 목표 Pose · 명령 / 피드백
                 ▼
RoArm-M3 ESP32 Custom Firmware
  - UART0 JSON · ArmKinematics IK/FK · JointMapper
  - 7개 서보 피드백 수집 / Snapshot
  - 외부 PID 연산 경로 (구현, 물리 동작 미검증)
  - 다축 출력 / 오류 처리 / 안전 제한 (개발 중)
                 │
                 ▼
           ST3215 서보 × 7
```

**판단과 제어의 역할**

- **사용자:** 수행할 작업과 목표를 지정하고, 운용 여부 및 중지·개입을 결정합니다.
- **상위 AI:** 향후 카메라·센서 정보를 활용해 물체 인식, 집기·놓기 등의 동작을 판단하고 구체적인 행동 명령을 생성하도록 계획합니다.
- **ESP32 펌웨어:** 상위 명령을 직접 검증·실행할 수 있는 하위 관절/모터 제어, 상태 피드백 및 오류 대응을 담당합니다. 안전 제한을 AI 판단에만 맡기지 않는 구조를 지향합니다.

현재 버전에는 AI 모델이나 상위 SBC Controller 연동 기능이 포함되어 있지 않습니다. ESP32는 X/Y/Z/T/R/G 목표 Pose의 IK/FK 및 저수준 모터 제어를 담당하고, 향후 Orange Pi 5+는 VLA/LLM, 이동·파지 계획, 주행·팔 Controller를 담당하는 구조를 목표로 합니다. ROS/ROS 2는 사용하지 않습니다.

## Architecture

### Class relationships (v0.16)

```mermaid
flowchart TD
    APP["app_main() / BoardInitAll()"] --> ACT["ArmCommandTask · Core 1"]
    APP --> MI["MotorInterface::Initialize()"]
    ACT --> ACI["ArmCommandInterface"]
    ACI --> AK["ArmKinematics · Inverse() / Forward()"]
    ACI --> MI
    MI --> JM["JointMapper · 6 joints ↔ 7 servos"]
    MI --> PID["PIDController2 × 7"]
    MI --> PFSM["ST3215ParameterFSM"]
    MI --> SERVO["ST3215 × 7 · packet / feedback"]
    MI --> SNAP["TripleSnapshot · commands / feedback"]
    SERVO --> HW["Physical ST3215 servos × 7"]
```

`ArmKinematics`와 `MotorInterface`는 상하 종속 관계가 아니라, 상위 `ArmCommandInterface`가 각각 호출하는 독립 모듈입니다. `JointMapper`는 `MotorInterface`에서 사용하는 정적 API이며, `PIDController2`와 `ST3215` 인스턴스는 각각 7개입니다. `ST3215ParameterFSM`은 초기 파라미터 검증 및 선택적 변경을 담당합니다.

### Command and feedback flow (v0.16)

```mermaid
flowchart TD
    A["UART0 / JSON 수신"] --> B["ArmCommandTask · Core 1"]
    B --> C["ArmCommandInterface"]
    C --> D["ArmKinematics · IK/FK"]
    C --> E["MotorInterface::SetJointTargets()"]
    E --> F["command_snapshot_"]
    F --> G["ServoTask · Core 0"]
    G --> H["PID / UART1 / ST3215 × 7"]
    H --> I["feedback_snapshot_"]
    I --> C
```

**명령별 분기:** `T=1041`은 `ArmKinematics::Inverse()`로 Cartesian 목표를 관절각으로 바꾼 뒤 목표를 저장합니다. `T=102`는 직접 관절각을 검증해 저장합니다. `ArmCommandInterface::Process()`가 ARMED 상태에서 주기적으로 `SetJointTargets()`를 호출합니다. `T=105` 피드백 요청은 `MotorInterface::GetJointFeedback()`과 `ArmKinematics::Forward()`를 거쳐 JSON을 반환합니다. `T=0`은 목표 해제와 비동기 DISARM 요청이며, 하드웨어 비상 정지를 보장하지 않습니다.

두 Task는 함수 호출 체인 하나로 동작하는 것이 아니라, `command_snapshot_` / `feedback_snapshot_`을 통해 서로 다른 실행 문맥에서 데이터를 교환합니다.

### Communication and execution

| Context | Role | Configuration |
| --- | --- | --- |
| ArmCommandTask | UART0 console JSON input, target refresh, feedback request | Core 1, priority 3, 20 ms loop |
| ServoTask | Servo communication FSM, PID, UART1 | Core 0, priority 5, 1 ms task loop |
| Host JSON | One JSON object per line via configured UART0 console | GPIO1/3, 115200 baud (configuration-dependent) |
| Servo bus | Seven servos, sequential READ and conditional SYNC_WRITE | UART1 GPIO19/18, 1 Mbps |

현재 UART0 표준 입력은 ESP-IDF 기본 비블로킹 콘솔 VFS 설정을 전제로 합니다. 실제 JSON 송수신은 아직 보드에서 검증되지 않았으며, 진단 로그와 JSON 응답이 같은 콘솔에 섞일 수 있습니다. 이동 보간 및 속도·가속도 제어는 미구현입니다.

### Supported JSON commands (software implementation)

```json
{"T":102,"base":0,"shoulder":0,"elbow":1.57,"wrist":0,"roll":0,"hand":3.14}
```

```json
{"T":1041,"x":235,"y":0,"z":234,"t":0,"r":0,"g":3.14}
```

```json
{"T":105}
```

```json
{"T":0}
```

`T=102` (관절각), `T=1041` (목표 Pose), `T=105` (FK 기반 피드백), `T=0` (비동기 DISARM 요청)을 처리합니다. 속도/가속도 옵션 `spd`, `acc`의 0이 아닌 값은 지원하지 않습니다. `T=105` 응답은 제조사 전체 포맷이 아닌 최소 커스텀 JSON입니다. JSON 명령을 한 번 수신한 목표는 내부에서 반복 발행하며, **명령 만료 및 통신 두절 안전 정책은 아직 미구현**입니다.

## Development Status

**v0.16 — IK/FK, JSON command interface and Application Task (build PASS; hardware test pending)**

| Area | Status |
| --- | --- |
| JointMapper (6 관절 ↔ 7 서보) | v0.15 소스 구현, 빌드 PASS |
| ArmKinematics IK/FK | v0.16 구현, 빌드 PASS; 전체 작업 공간 실기 검증 전 |
| ArmCommandInterface 및 JSON 명령 | v0.16 구현, 빌드 PASS; 실제 UART 송수신 미검증 |
| ArmCommandTask · Core 1 | v0.16 연결, 빌드 PASS; 실제 Task 실행 미검증 |
| ESP-IDF 프로젝트, UART 보드 초기화, ServoTask 시작 | 소스 구현 |
| ST3215 패킷 생성·응답 파싱 및 7개 서보 피드백 수집 | 소스 구현 |
| 7개 ID (11~17) 순차 INIT 모드 검증 후 READY | 소스 구현 |
| EEPROM 모드 변경 (Unlock → WRITE → READ BACK → Lock) | 구현, 기본 실행 금지 |
| 기본 초기화 모드 정책 | EEPROM WRITE 0, 현재 PWM_OPEN 모드 READ 검증 |
| 토크 제한 설정 | 구현, 초기화 자동 WRITE 기본 비활성화 |
| Command Snapshot → 7개 서보 SYNC_WRITE | 코드 경로 구현, PWM 출력 비활성화 |
| 외부 PID 계산 (PIDController2 × 7) | 구현, 게인 0 기본값 / 물리 출력 비활성화 |
| ChangeState/EnterState/ExitState (interface / comm) | 구현, 전환 시에만 훅 실행 |
| HOME/IDLE, 하드웨어 긴급 정지 | 미구현 (T=0은 DISARM 요청만 수행) |
| ESP-IDF v6.1 빌드 / 실물 서보 검증 | v0.16 빌드 PASS (개발자 확인) / 실물 미검증 |

기본값에서는 현재 모드가 목표 PWM_OPEN과 다르면 INIT이 실패하며, **EEPROM을 자동 변경하지 않습니다.** 토크 활성화 및 PWM 출력도 자동 실행하지 않습니다. 실물 구동 전에는 토크 해제 시 중력 낙하 위험, 직접 PWM 제어 적합성, 통신·정지 안전 조건을 별도로 확인해야 합니다.

## Project Layout

```text
main/
├── main.cpp                # app_main, ArmCommandTask and UART0 JSON dispatch
├── arm_command_interface.* # JSON parse, IK/FK calls, target refresh, feedback
├── arm_kinematics.*        # Cartesian Pose ↔ JointAngles
├── joint_mapper.*          # JointAngles[6] ↔ ServoPositions[7]
├── motor_interface.*       # seven-servo FSM, ServoTask, snapshots, PID
├── pid.h                   # PIDController2
├── st3215.*                # servo serial protocol and feedback
├── st3215_parameter_fsm.*  # mode, torque and parameter transactions
├── gpio_config.*           # UART board initialization
├── pins.h                  # board UART/GPIO definitions
├── shared_snapshot.h       # triple snapshot utilities
├── test_arm_kinematics.cpp # test source, excluded from firmware build
└── idf_component.yml       # espressif/cjson dependency
```

## Build

ESP-IDF 환경을 활성화한 뒤 프로젝트 루트에서:

```bash
idf.py set-target esp32
idf.py build
```

v0.16은 개발자 환경의 ESP-IDF v6.1에서 빌드 PASS로 보고되었습니다. 플래시, JSON 실통신, IK/FK 실기 정확성 및 실제 모터 동작은 별도로 검증해야 합니다.

개발 내역과 이후 변경 계획은 [update.md](update.md)를 참고하세요.


### Servo ARM/DISARM FSM (v0.14)

- Integrated `DISARMED, ARMING, ARMED, DISARMING` into the existing `MotorInterfaceState`; no separate servo-control FSM. Existing ChangeState/EnterState/ExitState hooks are retained.
- READY first READ-verifies Torque Enable=OFF on all seven servos, then enters DISARMED. A servo that is initially ON causes ERROR rather than automatically disabling torque and risking gravitational fall.
- DISARMED continues sequential feedback READ. Only ARMED can compute PID and pass the PWM transmit gate. ARMING/DISARMING stop normal communication and own the single UART through `ST3215ParameterFSM` Torque Enable WRITE + READ BACK per servo.
- `RequestServoOn()`, `RequestServoOff()` use atomic requests; ARM preconditions include current valid command/feedback. No automatic ARM at boot.
- **Safety defaults:** `MOTOR_TORQUE_WRITE_ENABLE=0`, `MOTOR_PWM_OUTPUT_ENABLE=0`, `MOTOR_EEPROM_WRITE_ENABLE=0`. ARM requests are rejected until hardware safety is validated.
- Partial torque activation may persist on ERROR; a physically tested safe-stop/rollback and gravity-safe support remain required before enabling torque writes.


## POSITION ARM dry-run safety check

In the current **POSITION** build, the physical torque and position output
compile guards remain disabled. Nothing in these diagnostic commands enables
a motor. Keep `MOTOR_TORQUE_WRITE_ENABLE=0` and
`MOTOR_POSITION_OUTPUT_ENABLE=0`.

- `{"T":211}`: display DISARMED state, feedback validity and output gates
- `{"T":212}`: read current seven encoder positions (hold candidate)
- `{"T":213}`: read-only ARM preview. Requires DISARMED, fresh feedback,
  position range 0–4095 and absolute reported servo velocity <= 50.
  Returns `dry_run:true` and prospective hold encoder positions, never
  publishes an output command or turns on torque.

`T=213` does **not** prove that physical ARM is safe: the servo may move
between the snapshot and torque enable; the manufacturer-specific
position/time/speed/acceleration format, safe first write, command handoff,
gravity support, partial torque-on rollback and motion limits are still
unverified. The compile-time guard intentionally prevents enabling physical
POSITION torque or output until these are designed and tested.

Previously observed sequential seven-servo feedback takes about 7.1 ms;
the 5 ms transmit-cycle budget is insufficient for physical output and
must be independently validated before enabling motion.

## Manufacturer Servo ON/OFF comparison (read-only reference)

The [Waveshare RoArm-M3-S JSON manual](https://www.waveshare.com/wiki/RoArm-M3-S_JSON_Command_Meaning)
defines `T=210,cmd=0` as torque OFF and `cmd=1` as torque ON. Source
inspection of the vendor example `uart_ctrl.h` and `RoArm-M3_module.h`
(`servoTorqueCtrl(254,cmd)`) reveals an **important behavioral difference**:

- ON (`cmd=1`): `EnableTorque(254,1)`.
- OFF (`cmd=0`): `Move_to_location()` **first**, then
  `EnableTorque(254,0)`. This is a **controlled park then release**,
  not an immediate harmless torque switch.
- During vendor park, driven shoulder ID 13 is temporarily torque-OFF
  while driving shoulder ID 12 moves; ID 13 is then re-enabled.
  A separate vendor boot `RoArmM3_moveInit()` can also perform
  servo-center calibration: it must not be invoked as part of OFF.

Reference factory park targets in encoder counts (ID 11 to 17):
`[2047,1023,not-commanded,3071,2047,2047,2047]`.
These are a **reference of this source version**, not approved safe
targets for a specific arm, mechanical calibration or current pose.

The new `{"T":214}` is a **read-only park preview** returning these
reference values and the largest absolute encoder delta. `null`
marks the driven shoulder ID 13, which receives no independent park
position target in this routine. This preview **does not move the arm**,
does not alter command snapshots and does not enable torque.

Do **not** treat `T=0`, a communications watchdog stop, or ERROR as
equivalent to a vendor park sequence. A park command requires verified
power, feedback, mechanical limits, supported load, controlled trajectory,
shoulder synchronization, and a deliberate stop-mode policy.

Until those checks and partial-torque rollback are implemented, the
compile-time POSITION output/torque lock remains in force.


## Servo ON/OFF FSM integration (unverified physical output)

Current code contains a **guarded** Servo ON/OFF execution path. Physical
actuation is **OFF** by default: `MOTOR_PHYSICAL_SERVO_ENABLE=0`,
`MOTOR_TORQUE_WRITE_ENABLE=0`, `MOTOR_POSITION_OUTPUT_ENABLE=0`.
Only deliberate opt-in to **all three** can compile with physical torque
and POSITION output; do not change these defaults on an unsupported arm.

Command meanings in POSITION:
- `T=210,cmd=1` (when explicitly enabled): DISARMED -> ARMING; capture
  7 fresh stationary encoder positions, write those exact goal counts while
  torque is off, verify goals and re-read actual positions within 8 counts,
  enable torque sequentially with readback verification, then ARMED. The
  initial ARMED command is the captured pose, **not** any prior JSON goal.
- `T=210,cmd=0`: ARMED -> PARKING; disable ID13 torque while moving other
  axes toward manufacturer-sourced park encoder goals
  `[2047,1023,null,3071,2047,2047,2047]`; compute step goals from each
  feedback sample with max +/−3 counts, require 10 consecutive stable
  feedback cycles, re-enable ID13, then DISARMING -> DISARMED only after
  seven torque-OFF readbacks. The reference pose is **not** calibrated
  to the individual robot and must not be assumed safe.
- `T=0`: bypasses park and requests torque-OFF immediately (can cause
  a dangerous gravity drop); neither UART failure nor ERROR guarantees
  physical servo torque-off.
- T102/T1041 motion is deliberately rejected during this ON/OFF phase.
  `T=211` reports state; T212/T213/T214 remain read-only.

**Before enabling physical output:** these changes have not been built
or tested by the assistant. Bench validation must include manufacturer
speed/acceleration and goal register semantics, joint hard limits, ID12/13
mechanical coupling, actual park trajectories and load support, timeout
handling, power cut-off and incomplete torque-release recovery. A
position-goal increment is not itself a safe mechanical-speed limit.
If park or torque verification enters ERROR, treat torque as UNKNOWN.


## 2026-11 Servo ON/OFF preflight safety update

The 2-task design remains intact: `ArmCommandTask` on Core 1 handles
the host UART0 / JSON interface, while `ServoTask` on Core 0 owns
both MotorInterface control and the servo UART1 bus.

`T=211` now includes `torque_off_verified`, which is only true
after **all seven** servo torque-enable registers have been checked
OFF, or after a complete successful seven-servo OFF transaction with
readback. It becomes false during ARMING, DISARMING, and ERROR. An
output-inhibit flag is **not** evidence that physical torque is OFF.

A new independent `MOTOR_VENDOR_SHOULDER_PARK_ENABLE=0` build guard
prevents entry to factory-style PARKING before the dangerous ID13
shoulder-release sequence is mechanically validated. `T=210,cmd=0`
is rejected while this guard is off (T=0 still requests the separate
immediate torque release path when physical torque control is enabled).
This is deliberate: avoiding an accidental factory park is safer than
attempting a trajectory with unverified coupling and joint limits.

During PARKING, immediate-stop handling no longer changes the UART
owner while a parameter request is still in flight; it drains the
in-progress transaction before requesting torque release. A failed
transaction enters ERROR; torque state then remains unknown.

**The shipped firmware still keeps all hardware torque and POSITION
outputs disabled.** All checks must be repeated by a local ESP-IDF
build plus supported-arm testing before any physical enablement.


## No-park Servo ON/OFF bench command (guarded; 2026-11)

The Servo ON/OFF-only bench path is separate from factory `T=210,cmd=0`
(which parks before releasing torque). **All shipped physical write gates
remain zero**.

- `{"T":210,"cmd":1}`: request servo ON from DISARMED when physical
  torque writes are enabled, via current-position HOLD preflight.
  The reply `accepted` only means the command was queued; query
  `{"T":211}` to observe the actual FSM state.
- `{"T":215,"cmd":0}`: custom **no-park servo OFF** bench request,
  accepted only from ARMING or ARMED with torque writes enabled. It
  requests the existing 7-servo DISARMING / register readback sequence,
  never a mechanical park. This **can cause the unsupported arm to fall**.
  `T=211` must show `DISARMED` and `torque_off_verified:true` after
  completion; otherwise treat physical torque as unknown.
- `{"T":210,"cmd":0}`: still reserved for the factory-derived PARK
  path and rejected by default because
  `MOTOR_VENDOR_SHOULDER_PARK_ENABLE=0`.
- `{"T":0}`: emergency software OFF request; not a hardware E-stop.
- The ARMING FSM now times out after 5 seconds and cannot falsely
  claim successful servo OFF if a UART transaction or torque release
  remains unverified.

**Test sequence while all physical output macros stay zero:**
Build and flash on the target, confirm `T=211` reports
`DISARMED`, `feedback_valid:true`, `torque_off_verified:true`, all
output gates false. Confirm `T=215,cmd=0` and `T=210,cmd=1` both
return `motor_unavailable`; repeat existing T212–T214 read-only
diagnostics. This is a code-path/regression check, **not** a physical
Servo ON/OFF test. Do not flip hardware output gates or attempt
unsupervised servo activation without a mechanical support, load-limit,
firmware and emergency power-stop test plan.


## Supervised physical Servo ON / manufacturer Park OFF bench (2026-11-26)

The current `main` branch is now a **physical-actuation supervised bench build**,
**not** a passive read-only diagnostic build. The following settings were
explicitly switched to 1 in `main/motor_interface.h`:

```cpp
#define MOTOR_TORQUE_WRITE_ENABLE 1
#define MOTOR_POSITION_OUTPUT_ENABLE 1
#define MOTOR_PHYSICAL_SERVO_ENABLE 1
#define MOTOR_VENDOR_SHOULDER_PARK_ENABLE 1
```

`MOTOR_PWM_OUTPUT_ENABLE=0`, `MOTOR_EEPROM_WRITE_ENABLE=0`, and
`MOTOR_INIT_TORQUE_LIMIT_ENABLE=0` remain OFF. T102/T1041 remain
rejected in POSITION-only validation mode. These macros can be reset to 0
to restore the previous passive diagnostic build.

**Do not flash with servos powered unless the arm is physically supported,
the real power-disconnect switch is within immediate reach, the joint
trajectory is free of obstructions, and the operator is positioned clear
of pinch points. A software STOP does not guarantee motor power removal.**

1. After boot, expect `T=211`: `state=DISARMED`,
   `torque_off_verified=true`, and all four physical/park feature
   flags true. This only verifies the initial torque-off registers.
2. Send `{"T":212}`, `{"T":213}`, `{"T":214}` while disarmed to
   inspect the **current encoder pose** and vendor park delta.
3. Send `{"T":210,"cmd":1}`. While all 7 motor goals are loaded
   from the current pose under torque OFF, the FSM verifies write
   readbacks and the present position before turning on torque.
   Poll `T=211` until `state=ARMED`. If the arm jerks, loses support,
   reports ERROR, or behaves unexpectedly, cut power at the switch.
4. Send `{"T":210,"cmd":0}` only with a clear and supported
   parking trajectory. The vendor-order park sequencer temporarily
   releases shoulder-driven motor ID13, moves base and driving shoulder,
   then wrist, roll, elbow, and gripper. It increments cumulative
   goals at most 3 encoder counts per 10ms, bounds tracking error,
   verifies shoulder coupling, and confirms target stability before
   reloading ID13's **current** target and restoring its torque.
   It then reads back and verifies torque-OFF for all seven motors.
   The 15-second timeout enters ERROR; it does not force a blind
   torque release or claim safety.
5. Check `T=211` again: only `state=DISARMED` with
   `torque_off_verified=true` confirms all seven torque-disable
   registers verified. The motors can then be moved by hand if their
   mechanical design and load permit; encoder feedback should continue.
6. `{"T":215,"cmd":0}` is the optional **no-park torque-release**
   test/abort command and is **not** the intended normal OFF sequence.
   Uncontrolled gravity motion can occur. `{"T":0}` is likewise a
   software stop, not an independent hardware emergency stop.

**Limits:** Physical actuation has not yet been built or tested on
hardware in this change. The servo's stored acceleration/speed settings
and individual mechanical travel limits are not calibrated by this
firmware; incremental goal updates cannot guarantee an upper bound on
actual joint speed or force. On ERROR or UART failure, physical torque
may still be ON. Never assume `state=ERROR` equals motors-safe.


## First live vendor PARK failure / fail-safe rollback (2026-11-26)

Initial live bench feedback: initial DISARMED verified; Servo ON physically
held the arm; `T=210,cmd=0` was accepted but later entered ERROR with
`Park aborted: coupled shoulder mismatch`. The preceding
`READ id=13 reg=TORQUE_ENABLE actual=1 expected=0 MISMATCH` is not on
its own proof that the torque-OFF write failed: the parameter FSM
normally reads the current register, logs the difference, then writes
and verifies the requested value. The hardware state at ERROR is unknown.

Root-cause code review found that the PARK MOVE path was checking
`id12 + id13 == 4094` **after ID13 had deliberately been torque
released**; that invariant only applies when both coupled servo
torques are engaged. The erroneous MOVE-phase coupling check was
replaced by diagnostic logging of both encoders. The initial
pre-release coupling preflight is unchanged.

**IMPORTANT**: As a conservative response to an actual hardware
ERROR, `MOTOR_VENDOR_SHOULDER_PARK_ENABLE` was reset to `0`
in `main/motor_interface.h`. The other supervised physical
Servo ON/OFF output macros remain enabled. Thus a newly flashed
build can still torque-on and process explicit no-park `T=215`
OFF, but `T=210,cmd=0` is **rejected**, not silently replaced
by an unparked torque release. This is intentional: do not run
a further unattended parking motion while the ID12/13 passive
shoulder movement has not been independently observed and verified.

Power down at the manual switch and physically support the arm
before touching the mechanism, reflashing or manually returning
it to a safe pose. ERROR does not verify that the motors are
unpowered. Review the complete torque transaction logs (including
`WRITE` and readback), inspect joint motion/clearance, and only
re-enable the vendor park guard after confirming the mechanism.


## MCU-only restart with ST3215 torque retained — boot recovery

When the ESP32 restarts but the ST3215 power remains on, servo RAM torque
registers can retain `Torque Enable=1`. This is **not** the same as a
POSITION mode EEPROM mismatch. The boot diagnosis now counts
`init_torque_on_count_` separately from true configuration mismatches.

- If all seven are torque OFF and mode checks pass:
  `INIT -> READY -> DISARMED` (readback verified).
- If one or more servos still have torque ON while all mode checks pass:
  `INIT -> BOOT_RECOVERY`. It does **not** send a servo position target,
  enable more torque, or silently release the arm. Feedback polling
  continues; `T=211` reports `state=BOOT_RECOVERY` with
  `torque_off_verified=false`.
- With the arm physically supported, `{"T":215,"cmd":0}` explicitly
  requests the existing seven-servo torque OFF and readback FSM:
  `BOOT_RECOVERY -> DISARMING -> DISARMED`.
- If operating mode/configuration is truly wrong, or UART reads fail,
  boot still enters `ERROR`; no blind EEPROM writes are attempted.
- Do **not** treat ESP32 reset as a mechanical recovery or safety stop.
  A boot-time *automatic* seven-servo torque release is deliberately
  omitted, because the arm may fall when no support is present.
  Re-enable normal `T=210,cmd=1` only after verified DISARMED.
- Vendor PARK remains disabled until physical shoulder movement is
  validated. Do not use `T=210,cmd=0` as an alternative from
  BOOT_RECOVERY.


## 2026-11-26: reboot while servo torque remains ON — revised diagnosis

A real bench log still showed `INIT diagnosis complete: mismatches=7` and
`INIT rejected: servo configuration mismatch` after restarting the ESP32
with all servos energized. Source inspection confirmed that the 7
`mismatches` corresponded to **operating-mode** readback mismatch,
rather than the separate `init_torque_on_count_` counter. The prior
INIT guard rejected the mode mismatch **before** checking retained
torque, so it could not enter BOOT_RECOVERY.

The new INIT decision prioritizes any confirmed retained torque
(`init_torque_on_count_ > 0`) and enters `BOOT_RECOVERY` **even if
mode mismatch diagnostics were also observed**. It still never
silently changes servo EEPROM or torque state.

With the robot physically supported, operator may use the explicit
`{"T":215,"cmd":0}` to release torque. After all seven servo torque
OFF readbacks succeed, firmware **restarts the INIT mode read-only
verification**. If a real operating-mode mismatch remains with the
torque OFF, it enters ERROR. Only a valid configuration can reach
`DISARMED`. Logs now include `INIT torque ON count=` and a
BOOT_RECOVERY message with both mismatch counts.

Do not infer that operating-mode mismatch is caused by torque being
ON: it is a separate observed result requiring the register-level
logs to establish the cause. Before retrying PARK, confirm the
complete `OPERATING_MODE actual/expected` results for all seven
servos and do not change EEPROM in response to a mismatch.
