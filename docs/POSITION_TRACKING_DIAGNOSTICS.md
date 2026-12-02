# Position Tracking Diagnostics (T232)

> **Documentation scope — v0.2.3 (2026-12-02):** Some examples describe prior PARK implementations. Current PARK stage 0 drives ID11+12+13 jointly; ID13 is passive only for the corresponding HOME Shoulder stage. Interpret older T232 run records using their original firmware revision. See [current firmware commands](CURRENT_FIRMWARE_COMMANDS.md) and [documentation index](README.md). Historical details below are retained for traceability.

This is observation only. No extra ST3215 READ/WRITE, goal changes, PID tuning,
torque changes, timeout changes, or changes to feedback freshness are introduced.
`servo_goal_readback` is **always null**: UART TX completion is not servo readback.

## Production data flow and timing

ServoTask wakes every 1 ms. Communication starts at a nominal 10 ms interval;
this is a scheduling target, not a measured guaranteed period. Position cycles
retain their 15 ms budget, 2 ms feedback-response timeout and 30 ms freshness.

1. `CommSendRequest/CommWaitResponse` reads 15 bytes from address 56 for each of
   ID11..17. Position, velocity and current are decoded with receive timestamps.
2. `CommProcess` validates the complete frame, advances HOME/PARK commanded goals
   from the previous commanded value by at most 5 counts (experimental HOME_PARK_STEP_COUNTS) (minimum goal interval
   10 ms), then copies them to `cycle_command_`. HOME publishes its internal
   target snapshot here, **before** UART TX.
3. `SendSyncPosition` serializes address 42, length 2 per included servo. Existing
   ID13 exclusion during passive shoulder motion remains unchanged. After the
   existing `SendRequest` returns, the recorder notes success or failure for its
   selected servo. There is no additional UART transaction or acknowledgement.
4. `CommComplete` publishes feedback and updates stable counters. It records after
   these counters are updated, before changing communication state to IDLE.
   Thus the feedback in a normal record was acquired **before that cycle's TX**;
   it is not proof of response to that TX. Compare timestamps across records.
5. `ChangeState` force-records the departing HOME/PARK state, before `ExitState`
   and `EnterState` can reset data. PARK's DISARMING tail retains the last PARK
   goals/feedback and their original feedback time, including a torque-off fault.

## Storage, lifecycle and concurrency

Each HOME/PARK entry allocates a monotonically increasing uint32 `run` (boot-local).
An initial record is taken **after** phase/command initialization; invalid commands
remain explicitly `command_valid:false`. Existing CommComplete recording remains
20 ms minimum, after stable counters. Additional event-only observations at HOME/PARK
state entry capture phase/stage/command-initialization/selected-goal transitions,
without adding periodic samples there. A forced exit record precedes ExitState.

Each of two fixed banks contains:

- **detailed:** 128 samples, 20,000 us periodic minimum plus forced/events; ring
  overwrite retains roughly the most recent 2.56 seconds. `overwritten` counts loss.
- **long_term:** 256 samples, 3,000,000 us minimum periodic interval **or events**.
  Events include start, phase/stage transition, command initialization, selected
  servo commanded goal first reaching final goal, and terminal transition.
  Nominal 480 s HOME needs about 161 periodic records, leaving approximately 94
  event slots and one terminal slot. PARK's 15 s window fits easily. These are
  coverage budgets, not changes to motion/watchdog timing. On event storms/long
  overruns, preserve the beginning and reserve the last slot for termination;
  discard other excess records, increment `dropped`, set `truncated:true`.

The long-term record cannot reconstruct high-frequency vibration over an entire
run. Use its phase chronology and the recent detailed tail together. Missing
cycles, stale feedback and buffer losses remain visible; no interpolation recovers
unobserved data. ID14 is selected at compile time (`SERVO_ID`, extensible 11..17).
ID13's passive target -1 is not a valid controlled target/error.

Lifecycle: IDLE -> RECORDING -> COMPLETED or FAILED. `frozen:true` additionally
marks fault protection; truncation/overwrite are independent coverage flags, not
motion states. Normal HOME completes only on the existing HOMING -> ARMED success
transition. PARK remains RECORDING through normal PARKING -> DISARMING and only
completes on the existing verified DISARMING -> DISARMED transition. Interruptions
are FAILED with OPERATOR_ABORT, never successful completion. ERROR/FAULT_HOLD
force a pre-exit sample and freeze both streams. Post-fault Hold TX/targets cannot
modify that bank. Recording completion does not itself mean torque OFF.

Retention is bounded and volatile: a new operation selects the other bank in O(1).
A frozen bank is pinned while later normal runs reuse the other bank. With **two
fault banks**, the next operation evicts the older fault; `evicted_run` reports the
replaced ID. Without faults, the latest two runs are retained. Query `previous_run`
to retrieve the other bank. No automatic buffer clearing, bulk copying, rearm UART
command or new control command is introduced. This replaces the old single-bank
"first fault until reboot, no later recordings" limitation. Download important
runs before subsequent operations or reboot. Unknown/evicted run returns no sample.

ESP32 compiler: Sample **88 bytes**, Recorder **67,752 bytes** (two banks and all
metadata), versus previous 11,304 bytes: +56,448 bytes. Static budget is 70 KiB.
No arrays are allocated on task stacks. Start resets metadata only. Append and
lookup are O(1), at most two sample writes under one short portMUX; formatting is
outside the lock in CommandTask. No dynamic allocation, file IO, JSON logging or
extra UART transaction occurs in ServoTask. Existing UART1 ownership, 100 Hz
communications and 30 ms freshness limits are unchanged.

## Sample fields

| Field | Meaning / generation |
|---|---|
| `seq`, `run` | Monotonic uint32 record sequence and operation capture number |
| `timestamp_us` | ESP monotonic clock at record creation, not wall clock |
| `operation` | 1=PARK, 2=HOME; originating operation, even after failure |
| `phase` | Raw internal enum: HOME 0..9, PARK 0..5; NOT T229's phase+1 |
| `stage` | Selected movement stage; HOME phase 9/stage 0 is MOVE_ELBOW |
| `servo_id` | Compile-time selected ID, default 14 |
| `final_goal` | Unchanged HOME_GOALS/PARK_GOALS reference |
| `commanded_goal` | Current cumulative home_command_/park_command_ value |
| `command_valid` | Command initialization completed; false means ignore goal/error interpretation |
| `last_tx_goal` | Last selected-servo position whose existing UART SendRequest succeeded |
| `tx_timestamp_us` | Time that successful send returned, not motor arrival time |
| `tx_status` | 0=NONE, 1=SENT, 2=FAILED, latest selected-servo send attempt |
| `tx_valid` | A successful TX exists in this capture; failure preserves previous successful goal/time |
| `servo_goal_readback` | Always null; ST3215 Goal Position has NOT been read |
| `present_position/velocity/current` | Last decoded selected-servo raw feedback; current is not converted to amperes |
| `feedback_timestamp_us` | Original receive-completion time, never replaced by record time |
| `feedback_valid` | A decoded value exists, NOT a claim that it is fresh or a complete seven-servo frame |
| `feedback_age_us` | record time minus feedback time; -1 when unavailable; >30000 means stale |
| `target_error` | final_goal minus present_position; meaningful only with valid command/feedback and final_goal >=0 |
| `tracking_error` | commanded_goal minus present_position; same validity requirement |
| `stable_count` | Last completed-cycle counter; normal record is after its update; fault may precede another update |
| `comm_state` | 0 IDLE, 1 SEND_REQUEST, 2 WAIT_RESPONSE, 3 NEXT_MOTOR, 4 PROCESS, 5 SYNC_WRITE, 6 COMPLETE, 7 RX_RECOVERY |
| `reason` | 0 none, 1 timeout, 2 position-send failure, 3 generic ERROR transition, 4 generic FAULT_HOLD, 5 operator hold abort, 6 HOME tracking/range guard |
| `event_flags` | bit 1=start, 2=phase/stage, 4=selected commanded goal reached, 8=periodic/non-transition, 16=terminal; command-validity-only events may have zero bits |
| `terminal` | Originating operation exited; normal PARK -> DISARMING is not terminal yet |

Reason is a software trigger category, not proof of PID instability, low torque,
mechanical obstruction, or servo register failure. Generic faults must be correlated
with existing ESP-IDF errors and T211/T222/T229. Missing values are numeric storage
defaults with false validity flags, never evidence of a real zero position.
State fault snapshots retain HOME goals even when FAULT_HOLD captures a different
current-position hold target. No post-fault goal is substituted for a HOME goal.

## Read-only protocol

T211/T221/T229 are unchanged. T232 reads ESP32 memory only. Legacy requests remain:

```json
{"T":232}
{"T":232,"seq":123}
```

New optional fields select a stream and retained run (0 or omitted means latest):

```json
{"T":232,"record_type":"long_term"}
{"T":232,"record_type":"detailed","run":3,"seq":125}
{"T":232,"record_type":"long_term","run":3,"seq":19}
```

`record_type` is detailed (default) or long_term. Both streams have independent
monotonic uint32 sequences; `(boot/session,run,record_type,seq)` is the sample key.
`seq:0` means newest. Negative/fractional/out-of-uint32 sequence/run and unknown
record types are rejected. Clients stop downloads spanning uint32 wrap; these
counters are not persistent across MCU reboot. There is no request_id.

Metadata in every non-error response:

| Field | Meaning |
|---|---|
| T, ok, sample | 232; found or absent; one record or null |
| sample_valid | Record exists; command/feedback validity remain separate flags |
| run, previous_run, evicted_run | Selected run, other retained bank, last replaced bank ID |
| record_type, count, oldest_seq, newest_seq | Selected stream and available bounds |
| status, recording, completed, frozen | IDLE/RECORDING/COMPLETED/FAILED and independent freeze flag |
| start_us, end_us | ESP monotonic operation timestamps, end=0 while recording |
| terminal_reason | Existing Reason code; NONE on success, nonzero on failure/interruption |
| overwritten | Detailed records replaced by ring overwrite in this run |
| truncated, dropped | Long-term capacity exhausted and skipped record count |

`ok:true` is not proof of current feedback, physical arrival, stopped motion or
torque OFF. `servo_goal_readback` stays null: no ST3215 register readback exists.
Reasons remain NONE=0, TIMEOUT=1, TX_FAILED=2, ERROR_TRANSITION=3, FAULT_HOLD=4,
OPERATOR_ABORT=5, TRACKING_OR_LIMIT=6. Generic reasons need T211/T222/T229/log context.

Responses are bounded by a checked **2048-byte** console formatting buffer.
One sample per query; no bulk JSON or UART1 request. GUI requests at <=2 Hz,
control/status always first; full downloads occur only after motion. A 384-record
bank needs at least about 192 seconds to download, longer if higher-priority reads
are due. Stable end metadata is required and each request is pinned to run/type/seq.
Empty/evicted samples or changed bounds stop the transfer as incomplete.

## Build, tests and remaining hardware checks

Commands (no hardware/serial ports):

```bash
python3 tools/position_tracking_check.py
python3 tools/position_tracking_integration_check.py
python3 tools/home_reference_source_check.py
python3 tools/parking_sequence_check.py
g++ -std=c++17 -O2 -I main main/test_tracking_runs.cpp -o /tmp/tracking-runs
/tmp/tracking-runs > /tmp/tracking-runs.jsonl
cd gui
.venv/bin/python -m unittest discover -s tests -q
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/tracking_runs_gui_smoke.py
```

Tests compile the **production** recorder/formatter and extracted production
recording/exit hooks and movement/stability logic. Fixtures cover 480 s HOME,
PARK remaining active until verified exit, phase/goal events, fault isolation,
positive/negative errors, failed TX, ring rollover, long-term overflow/terminal
reservation, pinned fault banks and run eviction. Actual C++ formatted T232 replies
are consumed by Python validation and by SerialWorker/FakeSerial/Qt plots/CSV.
The HOME source checker now compiles C++ constant expressions instead of incorrectly
passing `static_cast<int16_t>(3039 + PARK_ELBOW_OFFSET)` to Python int().

ESP-IDF 6.1 build: app binary 0x49b50 bytes (71% of 1 MiB app partition free),
DRAM 84,582 / 180,736 bytes, remaining static-link budget 96,154 bytes;
IRAM 48,411 / 131,072 bytes. These are link-time budgets, **not measured runtime heap**.
Compiler `-fstack-usage`: RecordPositionTracking 416 bytes, Recorder::Append 144,
ChangeState 48; HandleJsonLine 2336, Format 240, CommandTask 560. Existing ServoTask
4096 and CommandTask 6144 byte allocations were not changed. Frame counts are not
whole-call-chain/high-water proofs; libc/RTOS/interrupt costs require on-device
stack high-water and WCET measurements. Host Append benchmark is not ESP32 WCET.

Automated tests do not establish mechanical accuracy, UART timing under load,
actual torque-off verification or the cause of ID14 oscillation. For a separately
authorized supervised run, collect T211/T221/T222/T229 and both T232 streams after
normal HOME, normal PARK and a naturally occurring fault; verify start/end/phase,
FAULT_HOLD isolation, reported losses, CSV sequence coverage and stack/task timing.
Do not induce a fault or reboot a loaded arm just for diagnostics. No physical
motor operation, firmware flashing, commit or push was performed for this change.

## Integration verification record

- Fresh ESP-IDF 6.1 build directory: `/tmp/roarm-tracking-final-build`, all 1045 build steps completed.
- Firmware host checks: recorder/formatter, production adapter/exit/stability hooks,
  HOME reference, Parking movement/completion order, JointMapper and FK passed.
- 480-second HOME fixture: 128 detailed tail samples and 178 long-term samples,
  COMPLETED, no long-term truncation. A 400-event stress case reports truncation
  and retains its terminal sample in slot 256.
- GUI unit/Mock/Worker/integration suite: **116 tests passed**.
- Qt offscreen: **10 smoke suites passed**, including actual C++ responses through
  Fake Serial, merged trace pixels, CSV export and motion-time bulk suppression.
- No serial hardware, flash, physical movement, commit or push.

Changed production files: `main/position_tracking.h`, `main/motor_interface.cpp`,
`main/motor_interface.h`, `main/main.cpp`; `gui/app/tracking.py`,
`gui/app/widgets/tracking_panel.py`, `gui/app/protocol.py`, `gui/app/serial_worker.py`,
`gui/app/main_window.py`.
Tests: `main/test_position_tracking.cpp`, new `main/test_tracking_runs.cpp`,
`tools/position_tracking_check.py`, `tools/position_tracking_integration_check.py`,
`tools/home_reference_source_check.py`, `gui/tests/test_worker.py`, new
`gui/tests/test_tracking_runs.py`, new `gui/tests/tracking_runs_gui_smoke.py`.
Documentation: this file, `docs/CURRENT_FIRMWARE_COMMANDS.md`, `gui/README.md`.

Current PARK MOVE stages: 0=ID11+12, 1=ID15, 2=ID16, 3=ID17, 4=ID14.
Older recordings used a different stage order; interpret them using their firmware revision.
HOME phase/stage codes are unchanged; no unvalidated elbow-clearance stage was added.
