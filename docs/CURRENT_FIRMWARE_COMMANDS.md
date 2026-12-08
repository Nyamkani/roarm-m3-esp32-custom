# RoArm-M3 — 현행 JSON 명령 참조 (v0.2.4 / 2026-12-06)

> Source of truth: `main/main.cpp`, `main/arm_command_interface.cpp`, `main/motor_interface.h/.cpp` at the v0.2.4 main commit `c5bf014`. This is a supervised hardware-test build, **not** a safety-certified production motion controller.
>
> UART0 console: newline-delimited JSON, currently 115200 baud depending on configuration. UART1 1 Mbps is dedicated to ST3215. JSON acknowledgment **accepted != completed**; always poll `T211` and related status. Opening a host serial port can reset the ESP32.

> **v0.2.4 development build:** committed defaults are `MOTOR_CALIBRATION_TEST_BYPASS=1` (`application_readiness.h`), `MOTOR_POSITION_MOVE_OUTPUT_ENABLE=1` and `MOTOR_POSITION_STOP_OUTPUT_ENABLE=1` (`position_move.h`). These are active experimental settings, **not production-safe defaults**. The reported trial showed `calibration_valid=false`, `calibration_bypass_active=true`, `application_ready=true` after FULL HOME. Check the actual flashed build with T211/T240/T241. E-stop hardware is not established.

## 1. Command table

| T | Example | Function | Conditions / caveats |
|---|---|---|---|
| 0 | `{"T":0}` | Async no-park OFF request | Not a hardware E-stop; physical torque release is state-dependent |
| 241 | `{"T":241,"cmd":1}` / `{"T":241}` | Ordinary MOVE deceleration STOP request / query | Committed development output gate ON; ACK is not stop completion; see POSITION_MOVE_DEVELOPMENT.md |
| 102 | `{"T":102,"base":0,"shoulder":0,"elbow":1.7,"wrist":0,"roll":0,"hand":3.14}` | Joint target (rad) | Dedicated bounded software path; committed development gate ON; requires Application READY (test bypass may replace calibration admission) |
| 1041 | `{"T":1041,"x":0,"y":0,"z":0,"t":0,"r":0,"g":0}` | Cartesian target (mm/rad) | Rejected in current POSITION build |
| 105 | `{"T":105}` | FK pose feedback | Requires valid mapping/feedback; minimal custom JSON |
| 210 | `{"T":210,"cmd":1}` | ARM / torque ON with current-position hold | `DISARMED` only; `T211 state=ARMED` confirms completion |
| 210 | `{"T":210,"cmd":0}` | Dual-Shoulder PARK then torque OFF | `ARMED` with vendor park gate enabled; completion `DISARMED / PARK / COMPLETED` |
| 211 | `{"T":211}` | Motor/operation/safety status | Read-only |
| 212 | `{"T":212}` | Hold-position preview | `DISARMED`, read-only |
| 213 | `{"T":213}` | ARM stationary-pose preview | `DISARMED`, read-only |
| 214 | `{"T":214}` | PARK plan preview | `DISARMED`, read-only; **known ID14 goal mismatch** noted below |
| 215 | `{"T":215,"cmd":0}` | Explicit no-park torque OFF | `ARMED/ARMING/BOOT_RECOVERY` only; gravity/drop risk, physically support arm |
| 216 | `{"T":216}` | HOME dry-run preview | `ARMED`, read-only |
| 217 | `{"T":217,"cmd":1}` | BASE_ONLY HOME | Explicit build gates + `ARMED` and preview required |
| 217 | `{"T":217,"cmd":2}` | FULL HOME | Explicit full-home gates; must start near verified PARK pose (±40 counts for checked joints) |
| 218 | `{"T":218,"cmd":1}` | Future initialization | **Always rejected** (placeholder) |
| 219 | `{"T":219}` | Initialization readiness | Read-only; reports current initialization state |
| 220 | `{"T":220}` | Calibration metadata | Read-only; no verified calibration record |
| 221 | `{"T":221}` | Seven-servo raw encoder snapshot | Read-only; positions, velocities, age. Raw counts are not calibrated joint angles |
| 222 | `{"T":222}` | HOME safety gates / historical fault diagnostic | Read-only; history not live torque verification |
| 223 | `{"T":223,"cmd":1}` | Capture current-position HOLD bench target | `ARMED`, fresh stationary/pair-safe feedback |
| 224 | `{"T":224}` | HOLD test status | Read-only |
| 225 | `{"T":225,"cmd":1}` | Supervised bench FAULT_HOLD test | Bench-only, guarded; can affect control behavior |
| 226 | `{"T":226,"cmd":1}` | Resume verified bench FAULT_HOLD | Restricted to stable bench fault hold |
| 227 | `{"T":227}` | FAULT_HOLD test status | Read-only |
| 228 | `{"T":228,"cmd":1}` | Request HOME -> current-position FAULT_HOLD | Guarded, may fail if ID13 torque/communication uncertain |
| 229 | `{"T":229}` | HOME targets/phase/status | Read-only |
| 230 | `{"T":230}` | Last verified double INIT scan masks | Read-only, **not** live servo torque check |
| 231 | `{"T":231,"cmd":1}` | Explicit ERROR diagnostic recovery | `ERROR` only; triggers read-only INIT rescan, **does not change torque** |
| 232 | `{"T":232}` or `{"T":232,"seq":123}` | Stored position-tracking sample; optional `record_type:"detailed"/"long_term"`, `run` | Completed/fault run metadata and bounded single-sample read-only memory lookup; no ST3215 access. [Fields and capture lifecycle](POSITION_TRACKING_DIAGNOSTICS.md) |
| 233 | `{"T":233,"id":14}` to submit; `{"T":233}` for snapshot | ST3215 raw register diagnostics | DISARMED + verified torque OFF, ARMED, or ERROR; HOME/PARK BUSY; asynchronous READ via ServoTask; [schema and limits](ST3215_REGISTER_DIAGNOSTICS.md) |
| 234 | `{"T":234}` or `{"T":234,"counts_per_second":100}` | MOVE speed/query and separate MOVE status | Compatibility alias; volatile 10–300 counts/s, default 300; setting requires DISARMED and no pending control/diagnostics; no servo register write |
| 240 | `{"T":240}` or `{"T":240,"max_speed":300}` | General MOVE speed and request/execution diagnostics | RAM-only 10–300 counts/s, default 300; DISARMED-only setting; no servo register write |

`T102` uses a separately gated position path. In v0.2.4 the committed development MOVE and STOP gates are ON and Calibration Bypass is ON; INIT/ARMED/current-session FULL HOME/fresh safe feedback checks still apply. This does not establish mechanically valid calibration. `T1041` remains rejected. `T=218` initialization and physical calibration authorization are not implemented.

## 2. Supervised operation flows

### Normal parking and FULL HOME

1. From `DISARMED`, send `{"T":210,"cmd":1}`, poll `T211` for `ARMED`.
2. Send `{"T":210,"cmd":0}`, poll `T211` for `DISARMED` + `operation=PARK` + `operation_status=COMPLETED` + `torque_off_verified=true`.
3. Send `{"T":210,"cmd":1}` again, wait for `ARMED`.
4. Send `{"T":217,"cmd":2}` ONLY from the verified PARK pose and with appropriate arm support.
5. Poll `{"T":211}` / `{"T":229}` until `ARMED` + `HOME` + `COMPLETED` + `home_phase=COMPLETED`.

The operator reported a successful final response with `state=ARMED`, `operation=HOME`, `operation_status=COMPLETED`, `home_phase_code=11`, `feedback_valid=true`, and `home_id13_last_verified=ON`. The latter is *last verified*, not a continuous live torque measurement.

### ERROR recovery (do not blindly automate in a GUI)

1. Support the arm and inspect the cause. In `ERROR`, motor torque may remain physically enabled.
2. `{"T":231,"cmd":1}` requests a **read-only** re-initialization scan; `accepted` is not recovery completion.
3. Poll `T211` and `T230` until `DISARMED`, `BOOT_RECOVERY`, or `ERROR`.
4. If `BOOT_RECOVERY`, torque is present; use `{"T":215,"cmd":0}` **only if** an operator has mechanically supported the arm and explicitly authorized no-park release.
5. After torque OFF is verified, recheck `DISARMED` before ARM. A failed rescan remains `ERROR`.

A rescan never issues new goal, torque ON/OFF, or EEPROM writes. A busy parameter transaction or UART flush failure blocks recovery and may require an MCU reboot with arm support.

## 3. Current motor constants and checked behavior

- IDs 11..17: Base, Shoulder drive ID12, coupled Shoulder ID13, Elbow ID14, Wrist, Roll, Gripper.
- **Physical PARK final goals:** `[2047,1023,3071,3024,2047,2047,2047]`. Both Shoulder servos drive with Torque ON, in one SYNC_WRITE. **PARK no longer releases ID13 Torque.**
- **PARK stages:** ID11+ID12+ID13 → ID15 → ID16 → ID17 → ID14.
- **PARK entry:** fresh stationary feedback, confirmed Shoulder Torque ON and `abs(ID12+ID13-4094) ≤ 12`. Near-target reentry is allowed when each Shoulder is within ±10 counts of goal; otherwise the original opposed direction/minimum-travel checks remain.
- **PARK goal path:** first packet holds each servo's latest actual position; shared progress to ID12/13 goals 1023/3071, ≤5 counts change per servo per eligible 10ms goal-update interval. Other joints use the 5-count ramp.
- **Runtime safety:** independent ±64 Shoulder coupling tolerance, ±160 servo tracking limit, physical range/freshness checks and 15s overall PARK watchdog.
- **Stage completion:** successful final UART TX; distinct fresh feedback, final position error ±10 raw counts, velocity ±50, span ≤2 counts over 200ms. Previous ±15/10-cycle policy is historical.
- **HOME:** original passive-ID13 Shoulder alignment preserved; supervised reference `[2043,1703,2386,2927,1549,2048,2046]` is not persistent mechanical calibration.
- **T214 mismatch:** preview `[2047,1023,null,3071,2047,2047,2047]` is a **legacy vendor representation**, not current PARK. ID13 and ID14 differ (physical 3071 and 3024).
- **MOVE:** v0.2.4 T102/T241 output gates are ON in the development build. With FULL HOME and Calibration Bypass, a supervised CLI MOVE→STOP→new T102 MOVE sequence physically passed. T1041 stays rejected; GUI has a separate POSITION panel but generic JSON writes remain restricted. KCF integration not implemented.

## 4. GUI logging / telemetry contract

The firmware's default console logging has been reduced to **ERROR** severity. Periodic `POSITION FB` and `PERF` logging are individually disabled by compile flags, rather than by modifying the servo communication cadence. JSON request/response via `printf/puts` remains enabled.

- `T211`: motor/operation state, output gates, HOME phase and high-level feedback validity.
- `T221`: per-servo raw positions/velocities and oldest sample age. Recommended source for GUI joint plots.
- `T229`: HOME progression / targets; `T230`: last INIT double scan, not current torque.
- `T222`: guarded HOME safety flags and historical fault state.
- `T219/220`: initialization and calibration readiness.

The GUI should poll at an explicitly controlled rate, correlate requests/responses, not mistake `accepted` for completion, and present `ERROR` text lines separately from JSON. No unsolicited telemetry protocol is currently implemented. ESP-IDF bootloader/ROM messages may still appear at reset and are not controlled by runtime `esp_log_level_set`.

**Compile/debug controls**: `MOTOR_PERF_LOG_ENABLE`, `MOTOR_POSITION_FB_LOG_ENABLE` in `motor_interface.h`; `ARM_CONSOLE_LOG_LEVEL` in `main.cpp` (default `ESP_LOG_ERROR`). Raising runtime level exposes more logs, subject to ESP-IDF's compile-time max log level.

## 5. Validation status (2026-12-02)

**Developer-reported software checks:** ESP-IDF 6.1 build and PARK path/sequence/settlement, HOME, T232/T233 and GUI regressions PASS for the corresponding changes.

**Operator-reported bench tests:** approximately 5 low-Shoulder PARK runs (~ID12=980), five high-angle PARK runs near ID12=3126/ID13=978 (sum around 4100±5), and about ten additional HOME/PARK repeats without ERROR or TIMEOUT. An initial ~20-minute test and resumed test after approximately an hour were both normal. Test groups may overlap; this is not a continuous-hour endurance test.

**Remaining observations and gaps:** shaking at full extension / target arrival (unresolved cause), unquantified current/temperature/load sharing, no certified mechanical tolerance. General MOVE, persistent calibration, physical emergency stop, robust communication-loss handling and KCF integration are not complete. ERROR does not imply Torque OFF.

The detailed historical protocol is [JSON_COMMUNICATION_PROTOCOL.md](JSON_COMMUNICATION_PROTOCOL.md); PARK design and physical report are [PARK_DUAL_SHOULDER.md](PARK_DUAL_SHOULDER.md). Historical README/update entries retain original stage context.


### Application readiness update

T211 adds `application_ready` / `application_ready_reason`; `move_allowed` now
requires current-session FULL HOME plus validated INIT/calibration/feedback.
T219 reports the current boot INIT result independently of calibration.
T220 reads the immutable boot-loaded NVS record and reports storage, structural,
mechanical and fixed-JointMapper compatibility independently. No calibration
registration/write command is exposed; empty/invalid records keep MOVE blocked.
See [APPLICATION_READINESS.md](APPLICATION_READINESS.md). Motor FSM READY and
Application READY are different. Current development MOVE/STOP output gates are ON.


T211/T219 additionally report `calibration_bypass_active` (boolean, default false).
This development compile flag replaces only calibration admission, not actual
`calibration_valid`, NVS verification, FULL HOME, or physical MOVE/STOP gates.
See APPLICATION_READINESS.md, Development Calibration Bypass.

## v0.2.4 supervised hardware results (2026-12-06)

The operator observed T102 physical Base rotation, T241 stopping it mid-motion (`STOP_REQUESTED` → `STOPPED_HOLD`), and a *different* T102 target moving again to `SETTLED`. ID11 actual positions: **2044 → 1970 → 1953** counts. Max speed was set to **10 counts/s**. These observations do not prove accuracy across all joint positions, high-speed braking, calibration, load/collision safety or torque OFF. STOPPED_HOLD deliberately retains torque and is not hardware E-stop. The exact interrupted T102 target may be rejected (`INTERRUPTED_TARGET`) on replay; new-target MOVE is the tested resume method.

A prior absolute-angle command using outdated Shoulder positions failed with `INVALID_START_OR_PATH`. T102 target generation must use fresh measured joint positions; a small measured Shoulder correction is allowed within ±2 counts **per servo** under the current bounded admission rules.

Prior validation entries above describe historical host-only or earlier software configurations; use this section for the specific observed v0.2.4 physical sequence.


### T242 — Hardware Calibration 유지보수 시험 (기본 비활성)

`{"T":242,"id":14,"approve":true}`: 단일 ID 명시적 시험 접수.
`{"T":242}`: 진행/전후 Snapshot 조회. ID12/13, Broadcast, 자동 반복은 차단.
기본 TEST_DISABLED이며 `MOTOR_HARDWARE_CALIBRATION_TEST_ENABLE=1` 시험 이미지에서는
일반 ARM/HOME/PARK/MOVE를 부팅부터 차단한다. POST_VERIFIED도 기존 2047 좌표계 정합이나
Calibration Valid를 의미하지 않는다. [시험 절차와 오류 의미](HARDWARE_CALIBRATION_TEST.md) 참조.
