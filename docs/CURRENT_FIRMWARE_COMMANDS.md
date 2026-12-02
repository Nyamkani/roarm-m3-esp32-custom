# RoArm-M3 — 현행 JSON 명령 참조 (2026-12-01)

> Source of truth: `main/main.cpp`, `main/arm_command_interface.cpp`, `main/motor_interface.h/.cpp` on `feature/homing-fsm-gated`. This is a supervised hardware-test build, **not** a safety-certified production motion controller.
>
> UART0 console: newline-delimited JSON, currently 115200 baud depending on configuration. UART1 1 Mbps is dedicated to ST3215. JSON acknowledgment **accepted != completed**; always poll `T211` and related status. Opening a host serial port can reset the ESP32.

## 1. Command table

| T | Example | Function | Conditions / caveats |
|---|---|---|---|
| 0 | `{"T":0}` | Async no-park OFF request | Not a hardware E-stop; physical torque release is state-dependent |
| 102 | `{"T":102,"base":0,"shoulder":0,"elbow":0,"wrist":0,"roll":0,"hand":0}` | Joint target (rad) | Rejected in current POSITION build; ordinary MOVE disabled |
| 1041 | `{"T":1041,"x":0,"y":0,"z":0,"t":0,"r":0,"g":0}` | Cartesian target (mm/rad) | Rejected in current POSITION build |
| 105 | `{"T":105}` | FK pose feedback | Requires valid mapping/feedback; minimal custom JSON |
| 210 | `{"T":210,"cmd":1}` | ARM / torque ON with current-position hold | `DISARMED` only; `T211 state=ARMED` confirms completion |
| 210 | `{"T":210,"cmd":0}` | Vendor-style PARK then torque OFF | `ARMED` with vendor park gate enabled; completion `DISARMED / PARK / COMPLETED` |
| 211 | `{"T":211}` | Motor/operation/safety status | Read-only |
| 212 | `{"T":212}` | Hold-position preview | `DISARMED`, read-only |
| 213 | `{"T":213}` | ARM stationary-pose preview | `DISARMED`, read-only |
| 214 | `{"T":214}` | PARK plan preview | `DISARMED`, read-only; **known ID14 goal mismatch** noted below |
| 215 | `{"T":215,"cmd":0}` | Explicit no-park torque OFF | `ARMED/ARMING/BOOT_RECOVERY` only; gravity/drop risk, physically support arm |
| 216 | `{"T":216}` | HOME dry-run preview | `ARMED`, read-only |
| 217 | `{"T":217,"cmd":1}` | BASE_ONLY HOME | Explicit build gates + `ARMED` and preview required |
| 217 | `{"T":217,"cmd":2}` | FULL HOME | Explicit full-home gates; must start near verified PARK pose (±40 counts for checked joints) |
| 218 | `{"T":218,"cmd":1}` | Future initialization | **Always rejected** (placeholder) |
| 219 | `{"T":219}` | Initialization readiness | Read-only; initialization currently not complete |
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

`T=102/1041` input handling remains blocked by `move_allowed=false`. `T=218` initialization and physical calibration authorization are not implemented.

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

## 3. Motor constants and checked behavior

- IDs 11..17: Base, Shoulder drive, Shoulder follower (ID13), Elbow, Wrist, Roll, Gripper.
- Vendor-style PARK goal raw counts: `[2047, 1023, null, 3024, 2047, 2047, 2047]`. ID13 is released/reattached in a controlled sequence, not given a direct PARK target.
- Physical HOME reference: `[2043, 1703, 2386, 2927, 1549, 2048, 2046]`; HOME command for ID13 is passive. These are supervised physical test pose references, **not** verified persistent calibration.
- PARK stage settling condition: ±15 raw counts and reported absolute speed ≤50; 10 stable communication cycles required. Tracking deviation limit ±160 remains independent.
- Shoulder coupling guard: ID12 + ID13 near 4094 within configured tolerance 64 (checks depend on phase).
- Entry preflight ARM/PARK/HOME: bounded 500 ms freshness retries; per-servo age limit remains 30 ms. **T217 admission path still calls a separate immediate HOME preview** before the FSM's bounded check.
- **Known defect:** `T214` preview currently displays ID14=3071, while the actual `PARK_GOALS` value is 3024. Until fixed, the GUI must not use the preview as an authoritative physical park target.

## 4. GUI logging / telemetry contract

The firmware's default console logging has been reduced to **ERROR** severity. Periodic `POSITION FB` and `PERF` logging are individually disabled by compile flags, rather than by modifying the servo communication cadence. JSON request/response via `printf/puts` remains enabled.

- `T211`: motor/operation state, output gates, HOME phase and high-level feedback validity.
- `T221`: per-servo raw positions/velocities and oldest sample age. Recommended source for GUI joint plots.
- `T229`: HOME progression / targets; `T230`: last INIT double scan, not current torque.
- `T222`: guarded HOME safety flags and historical fault state.
- `T219/220`: initialization and calibration readiness.

The GUI should poll at an explicitly controlled rate, correlate requests/responses, not mistake `accepted` for completion, and present `ERROR` text lines separately from JSON. No unsolicited telemetry protocol is currently implemented. ESP-IDF bootloader/ROM messages may still appear at reset and are not controlled by runtime `esp_log_level_set`.

**Compile/debug controls**: `MOTOR_PERF_LOG_ENABLE`, `MOTOR_POSITION_FB_LOG_ENABLE` in `motor_interface.h`; `ARM_CONSOLE_LOG_LEVEL` in `main.cpp` (default `ESP_LOG_ERROR`). Raising runtime level exposes more logs, subject to ESP-IDF's compile-time max log level.

## 5. Validation status and deferred work

**Observed single-run PASS**: ARM, vendor PARK, FULL HOME completion, ERROR → INIT double scan → BOOT_RECOVERY; operator-confirmed T215 subsequent recovery. Source change ±15 PARK settling has not been independently regression-tested enough to establish repeatability.

**Deferred to Ubuntu 24.04 GUI**: multi-run park/home cycle tests, negative recovery cases, status/latency logging, stage timeout analysis, fault-injection policy, and future MOVE/calibration workflows. General MOVE authorization, persisted calibration, physical E-stop, and communication-loss safety are NOT established.

See `docs/JSON_COMMUNICATION_PROTOCOL.md`, `docs/HOMING_FSM_DESIGN.md`, `docs/INITIALIZATION_INTERLOCK.md`. Historical README sections may describe older software states; this document is for the current bench branch.
