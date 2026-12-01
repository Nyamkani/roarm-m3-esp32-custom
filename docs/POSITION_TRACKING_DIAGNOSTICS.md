# Position Tracking Diagnostics (T232)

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
   from the previous commanded value by at most 3 counts (minimum goal interval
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

## Storage and concurrency

`tracking::Recorder` is a statically allocated 128-entry ring, selected servo
ID14, minimum periodic interval 20,000 us (50 Hz). Change the compile-time
`SERVO_ID` in `position_tracking.h` to select another ID11..17. Only one servo is
recorded; IDs are not selected through JSON. ID13 has final goal -1 during these
operations (passive shoulder); its final-goal error must not be interpreted as
a commanded target error. Its skipped SYNC_WRITEs do not update TX history.

ESP32 Xtensa compiler size probe: Sample 88 bytes, Recorder 11,304 bytes
(host Recorder 11,312 bytes). Firmware has a compile-time
16 KiB maximum recorder budget. Nominal history is approximately 2.56 seconds;
actual span depends on valid cycle completion and forced transition samples.
The buffer retains recent history, not an entire 90-second HOME stage. 50 Hz
sampling cannot resolve oscillation above the sampling limit and is not a
measurement of the servo's internal control loop.

One short `portMUX` critical section copies one sample or updates ring metadata.
It never scans/clears all 128 entries, formats JSON or accesses UART while locked.
ServoTask is the sole writer; CommandTask copies a single view under the lock,
then formats it after unlocking. No diagnostic allocation, file IO or string
output occurs on ServoTask. Existing console parsing allocations are unchanged.

Normal operation starts a fresh capture on HOME/PARK entry; sequence numbers
continue and `run` increments. Success preserves the last capture until another
HOME/PARK. An ERROR/FAULT_HOLD transition force-appends a terminal sample even
inside the 20 ms interval, then freezes the ring. Neither subsequent hold writes,
recovery nor a new operation can overwrite it. **There is no clear/rearm command;
the first frozen capture remains until MCU reboot and is volatile across reboot.**
Export the frozen capture before any later supervised session/reboot. Do not
reboot a loaded mechanism merely to clear diagnostics.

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
| `terminal` | Originating operation exited; normal PARK -> DISARMING is not terminal yet |

Reason is a software trigger category, not proof of PID instability, low torque,
mechanical obstruction, or servo register failure. Generic faults must be correlated
with existing ESP-IDF errors and T211/T222/T229. Missing values are numeric storage
defaults with false validity flags, never evidence of a real zero position.
State fault snapshots retain HOME goals even when FAULT_HOLD captures a different
current-position hold target. No post-fault goal is substituted for a HOME goal.

## Read-only protocol

T232 was checked against the local main.cpp/arm_command_interface.cpp dispatch
and documented command tables (T0, 102/1041/105 and 210..231). It is new here,
not a claim of compatibility with another vendor firmware's command allocation.
Existing T211/T221/T229 are unchanged.

`{"T":232}` or `{"T":232,"seq":0}` returns the latest stored sample.
`{"T":232,"seq":123}` returns exactly sequence 123, if still retained.
Negative, fractional, nonnumeric and out-of-uint32 sequence arguments are rejected.
An empty/expired sequence returns `ok:false,sample:null` and current bounds.
`ok:true` means a record was found, **not that motion or feedback is valid**.
Sequence 0 is reserved by the lookup API for latest; clients should end a capture
well before uint32 sequence wrap (about 2.7 years at 50 Hz).

Example shape (values illustrative, not a hardware capture):

```json
{"T":232,"ok":true,"count":128,"oldest_seq":44,"newest_seq":171,"run":1,"frozen":true,"sample":{"seq":171,"timestamp_us":90000000,"operation":2,"phase":9,"stage":0,"servo_id":14,"final_goal":2927,"commanded_goal":2927,"command_valid":true,"last_tx_goal":2927,"tx_status":1,"tx_valid":true,"tx_timestamp_us":89995000,"servo_goal_readback":null,"present_position":2942,"present_velocity":0,"present_current":0,"feedback_valid":true,"feedback_timestamp_us":89993000,"feedback_age_us":7000,"target_error":-15,"tracking_error":-15,"stable_count":0,"comm_state":0,"reason":1,"terminal":true}}
```

Response formatting has a 1536-byte buffer, checked for truncation; no full-buffer
dump is offered. At 115200 baud a roughly 800-byte sample occupies about 70 ms on
UART0; poll sequentially, suggested <=2 Hz while operating. Dump a frozen buffer
one request/response at a time using oldest_seq..newest_seq. A live ring can roll
over while exporting: honor missing-record results instead of merging runs.
This UART0 bandwidth is separate from ServoTask UART1. No new UART1 traffic exists.

## Verification and limitations

Run `python3 tools/position_tracking_check.py` and
`python3 tools/position_tracking_integration_check.py`, plus
`python3 tools/parking_sequence_check.py`. Tests compile production recorder,
formatter and Parking movement/completion logic with host g++; validate signed
errors, failed-TX history, timestamp retention, rate limiting, wrap, freeze,
post-fault hold isolation, bounded JSON and production hook order.

Host append benchmark excludes ESP32 FreeRTOS locks, feedback copy and contention.
It is **not ESP32 worst-case execution time verification**. Review firmware .map
size and later measure ServoTask execution time and stack high-water marks on
hardware without changing timing limits. CommandTask keeps its existing 6144-byte
stack; JSON formatting adds a bounded 1536-byte local buffer. ServoTask does not
allocate this formatting buffer.

For a separately authorized supervised run, collect T211/T221/T229 plus T232;
export all frozen records before reboot. Plot actual/commanded/last-TX positions,
signed errors, velocity and raw current against receive timestamps. Record load,
pose of distal joints and firmware version. A final TX of 2927 with actual 2942
still does not prove the servo register contains 2927: register readback, actual
PID/deadband/speed/acceleration/torque settings and physical oscillation cause
remain unknown. No motor movement or physical accuracy/safety validation is part
of the host tests.
