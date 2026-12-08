#include <cstring>

#include "motor_interface.h"


static const char* TAG = "motor_interface";

esp_err_t MotorInterface::Initialize(
    const board_handles_t& board)
{
    calibration_snapshot_ = arm_calibration::Load(); // Before ServoTask; no UART access
    calibration_valid_.store(calibration_snapshot_.valid);
    uart_num_ = board.servo_uart;
    parameter_fsm_.SetPort(uart_num_);

    // Initialize all motor objects
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        esp_err_t ret = motors_[i].Initialize(SERVO_IDS[i]);

        if (ret != ESP_OK)
            return ret;
    }

    // Configure PID before ServoTask can run; initial INIT entry is one-shot.
    InitializePID();
    EnterState(MotorInterfaceState::INIT);

#if MOTOR_IO_MODE == MOTOR_IO_TASK

    BaseType_t ret = xTaskCreatePinnedToCore(
        MainTask,
        "ServoTask",
        4096,
        this,
        5,
        &task_handle_,
        0
    );

    if (ret != pdPASS)
        return ESP_FAIL;

#endif

    ESP_LOGI(TAG, "Motor interface initialized");
    return ESP_OK;
}

const char* MotorInterface::GetApplicationReadyReason() const
{
    if (IsHardwareCalibrationBlocked()) return "HARDWARE_CALIBRATION_MAINTENANCE";
    // ServoTask publishes only a conservative oldest-feedback timestamp. No
    // additional consumer is introduced on the single-consumer TripleSnapshot.
    const uint32_t stamp=application_feedback_ms_.load();
    const uint32_t now=static_cast<uint32_t>(esp_timer_get_time()/1000);
    const bool safe=stamp!=0 && uint32_t(now-(stamp-1)) < FEEDBACK_TIMEOUT_US/1000;
    return application_readiness::Reason({IsInitializationComplete(),IsCalibrationValid(),
        GetState()==MotorInterfaceState::ARMED,session_full_home_.load(),safe,
        GetPositionMoveStatus()==position_move::Status::UNKNOWN,
        servo_request_.load()!=ServoRequest::NONE});
}

void MotorInterface::RequestServoOn() { if (IsHardwareCalibrationBlocked()) return; servo_request_.store(ServoRequest::ON); }
void MotorInterface::RequestServoOff() { servo_request_.store(ServoRequest::OFF); }
void MotorInterface::RequestServoPark() { if (IsHardwareCalibrationBlocked()) return; servo_request_.store(ServoRequest::PARK); }
void MotorInterface::RequestServoHome() { if (IsHardwareCalibrationBlocked()) return; servo_request_.store(ServoRequest::HOME); }

bool MotorInterface::RequestErrorRecovery()
{
    // A recovery is only a diagnostic rescan; it does not release torque.
    if (GetState() != MotorInterfaceState::ERROR)
        return false;
    ServoRequest expected = ServoRequest::NONE;
    return servo_request_.compare_exchange_strong(
        expected, ServoRequest::ERROR_RECOVERY);
}

bool MotorInterface::RequestServoHomeScoped(HomeScope scope)
{
    if (IsHardwareCalibrationBlocked()) return false;
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_HOME_EXECUTION_ENABLE && MOTOR_TORQUE_WRITE_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE
    if (GetState() != MotorInterfaceState::ARMED ||
        (scope == HomeScope::FULL && !MOTOR_HOME_ALLOW_FULL_EXECUTION))
        return false;
    ServoRequest expected = ServoRequest::NONE;
    home_scope_requested_.store(scope);
    return servo_request_.compare_exchange_strong(expected, ServoRequest::HOME);
#else
    (void)scope;
    return false;
#endif
}

bool MotorInterface::RequestHomeHoldAbort()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_HOME_EXECUTION_ENABLE
    if (GetState() != MotorInterfaceState::HOMING)
        return false;
    ServoRequest expected = ServoRequest::NONE;
    return servo_request_.compare_exchange_strong(expected, ServoRequest::HOME_HOLD_ABORT);
#else
    return false;
#endif
}

// This is a supervised stationary HOLD test, not general MOVE or
// autonomous error recovery. The ServoTask owns all UART1 operations.
bool MotorInterface::RequestCurrentHoldTest()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_POSITION_OUTPUT_ENABLE
    if (GetState() != MotorInterfaceState::ARMED || IsPositionMoveBusy())
        return false;
    const auto old_status = hold_test_status_.load();
    if (old_status == HoldTestStatus::PENDING ||
        old_status == HoldTestStatus::CAPTURED ||
        old_status == HoldTestStatus::WRITE_SENT)
        return false;
    ServoRequest expected = ServoRequest::NONE;
    if (!servo_request_.compare_exchange_strong(expected, ServoRequest::HOLD_TEST))
        return false;
    hold_test_status_.store(HoldTestStatus::PENDING);
    return true;
#else
    return false;
#endif
}

bool MotorInterface::RequestFaultHoldBenchTest()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_POSITION_OUTPUT_ENABLE
    if (GetState() != MotorInterfaceState::ARMED || IsPositionMoveBusy())
        return false;
    ServoRequest expected = ServoRequest::NONE;
    if (!servo_request_.compare_exchange_strong(expected, ServoRequest::FAULT_HOLD_TEST))
        return false;
    fault_hold_status_.store(FaultHoldStatus::REQUESTED);
    return true;
#else
    return false;
#endif
}

bool MotorInterface::RequestFaultHoldBenchResume()
{
    if (GetState() != MotorInterfaceState::FAULT_HOLD ||
        !fault_hold_bench_test_ ||
        fault_hold_status_.load() != FaultHoldStatus::STABLE)
        return false;
    ServoRequest expected = ServoRequest::NONE;
    return servo_request_.compare_exchange_strong(
        expected, ServoRequest::FAULT_HOLD_RESUME);
}

bool MotorInterface::GetHoldTestTarget(MotorCommandFrame& out)
{
    return hold_test_target_snapshot_.ReadData(out);
}

ST3215* MotorInterface::GetMotor(size_t index)
{
    if (index >= MOTOR_COUNT)
        return nullptr;

    return &motors_[index];
}

void MotorInterface::SetCommandFrame(
    const MotorCommandFrame& frame)
{
    command_snapshot_.Write(frame);
}

bool MotorInterface::SetJointTargets(
    const JointAngles& target)
{
    ServoPositions positions{};

    // 6개 관절 각도 → 7개 서보 목표 엔코더
    if (!JointMapper::ToServoPositions(target, positions))
    {
        return false;
    }

    MotorCommandFrame command{};

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        command.motors[i].target_position =
            positions.counts[i];
    }

    // 기존 Snapshot 경로 재사용
    SetCommandFrame(command);

    return true;
}


bool MotorInterface::SetPositionMoveSpeed(int speed)
{
    if (!position_move::ValidSpeed(speed) || GetState() != MotorInterfaceState::DISARMED ||
        IsRegisterDiagnosticsBusy() || servo_request_.load() != ServoRequest::NONE)
        return false;
    move_speed_.store(speed);
    return true;
}

bool MotorInterface::RequestPositionMoveStop()
{
    // CommandTask publishes only an atomic state. UART/goal/epoch belong to ServoTask.
    if (!MOTOR_POSITION_MOVE_OUTPUT_ENABLE || !MOTOR_POSITION_STOP_OUTPUT_ENABLE ||
        !CanExecuteMove() || servo_request_.load() != ServoRequest::NONE) return false;
    auto expected=position_move::Status::RUNNING;
    return move_status_.compare_exchange_strong(expected, position_move::Status::STOP_REQUESTED);
}

void MotorInterface::AbortPositionMove(const char* reason)
{
    const auto status=move_status_.load();
    if (!move_active_ && status!=position_move::Status::ACCEPTED &&
        status!=position_move::Status::STOP_REQUESTED && status!=position_move::Status::STOPPING &&
        status!=position_move::Status::STOPPED_HOLD && status!=position_move::Status::SETTLING) return;
    move_reason_.store(reason);
    move_status_.store(position_move::Status::UNKNOWN);
    move_request_status_.store(position_move::Status::UNKNOWN);
    move_active_=false;move_finished_=false;
    move_epoch_.fetch_add(1);
    ResetPositionSettlement();
}

bool MotorInterface::RequestPositionMove(const JointAngles& target)
{
    const auto epoch = move_epoch_.load();
    auto admission=move_status_.load();
    if (admission==position_move::Status::STOP_REQUESTED || admission==position_move::Status::STOPPING || admission==position_move::Status::SETTLING ||
        admission==position_move::Status::UNKNOWN) return false;
    const auto hold_status=hold_test_status_.load();
    if (hold_status==HoldTestStatus::PENDING || hold_status==HoldTestStatus::CAPTURED ||
        hold_status==HoldTestStatus::WRITE_SENT) return false;
    ServoPositions positions{};
    MotorFeedbackFrame feedback{};
    int64_t age = 0;
    if (!MOTOR_POSITION_MOVE_OUTPUT_ENABLE || !CanExecuteMove() ||
        IsRegisterDiagnosticsBusy() || servo_request_.load() != ServoRequest::NONE ||
        !JointMapper::ToServoPositions(target, positions) ||
        !GetRawEncoderSnapshot(feedback, age)) return false;
    ServoPositions actual{};
    for (size_t i=0;i<MOTOR_COUNT;++i) actual.counts[i]=feedback.motors[i].position;
    JointAngles measured{};
    if (!JointMapper::ToJointAngles(actual, measured)) return false;
    position_move::Request request{positions.counts, epoch, move_speed_.load()};
    // Latest validated target wins; publication is not proof of execution.
    move_request_status_.store(position_move::Status::ACCEPTED);
    if (admission != position_move::Status::RUNNING && admission != position_move::Status::STOPPED_HOLD &&
        !move_status_.compare_exchange_strong(admission, position_move::Status::ACCEPTED)) return false;
    // Publish last: an immediate consumer must not have RUNNING/SETTLED
    // overwritten by a delayed producer-side ACCEPTED store.
    move_request_.Write(request);
    return true;
}

bool MotorInterface::ProcessPositionMove(int64_t now_us)
{
    const auto status=move_status_.load();
    // OFF/PARK/HOME use the existing mailbox and take priority at IDLE.
    if (servo_request_.load()!=ServoRequest::NONE) return true;
    if (status==position_move::Status::UNKNOWN) return true;
    if (status==position_move::Status::STOP_REQUESTED) {
        move_epoch_.fetch_add(1); // Discard every pre-stop target, including in-flight publication.
        move_finished_=false;
        ServoPositions actual{};
        bool safe=MOTOR_POSITION_STOP_OUTPUT_ENABLE && move_active_ && CanExecuteMove() &&
            ValidateFeedback(cycle_feedback_,now_us);
        for(size_t i=0;i<MOTOR_COUNT;++i) {
            const auto& fb=cycle_feedback_.motors[i];
            actual.counts[i]=fb.position;
            safe &= fb.valid && fb.timestamp_us<=now_us && now_us-fb.timestamp_us<=FEEDBACK_TIMEOUT_US &&
                std::abs(int(fb.position)-hold_command_.motors[i].target_position)<=position_move::TRACKING_LIMIT;
        }
        JointAngles measured{};
        safe &= position_move::ValidGoals(actual.counts) &&
            JointMapper::ToJointAngles(actual,measured,position_move::FEEDBACK_COUPLING_LIMIT);
        if (!safe) { AbortPositionMove("STOP_HOLD_UNSAFE"); EnterError(); return false; }
        position_move::Goals commanded{};
        for(size_t i=0;i<MOTOR_COUNT;++i) commanded[i]=hold_command_.motors[i].target_position;
        if (!move_stop_.Begin(move_trajectory_,commanded,now_us)) {
            AbortPositionMove(move_stop_.Error()); EnterError(); return false;
        }
        move_stop_goal_=hold_command_;
        move_deadline_us_=now_us+5000000;
        ResetPositionSettlement();
        move_reason_.store("NONE");
        move_status_.store(position_move::Status::STOPPING);
        return true;
    }
    if (status==position_move::Status::STOPPING || status==position_move::Status::SETTLING) {
        if (!ValidateFeedback(cycle_feedback_,now_us) || now_us>move_deadline_us_) {
            AbortPositionMove("STOP_FEEDBACK_OR_TIMEOUT"); EnterError(); return false;
        }
        ServoPositions actual{};
        for(size_t i=0;i<MOTOR_COUNT;++i) {
            actual.counts[i]=cycle_feedback_.motors[i].position;
            if (std::abs(int(actual.counts[i])-move_stop_goal_.motors[i].target_position)>position_move::TRACKING_LIMIT) {
                AbortPositionMove("STOP_TRACKING_ERROR"); EnterError(); return false;
            }
        }
        JointAngles measured{};
        if (!position_move::ValidGoals(actual.counts) ||
            !JointMapper::ToJointAngles(actual,measured,position_move::FEEDBACK_COUPLING_LIMIT)) {
            AbortPositionMove("STOP_FEEDBACK_ERROR"); EnterError(); return false;
        }
        if(status==position_move::Status::STOPPING) {
            if(!move_stop_.Advance(now_us)) {
                AbortPositionMove(move_stop_.Error()); EnterError(); return false;
            }
            for(size_t i=0;i<MOTOR_COUNT;++i)
                hold_command_.motors[i].target_position=move_stop_.Current()[i];
            move_stop_goal_=hold_command_;
            if(move_stop_.Finished()) {
                ResetPositionSettlement();
                move_status_.store(position_move::Status::SETTLING);
            }
        }
        return true; // SETTLING freezes the final deceleration goal.
    }
    SharedSnapshotFrame<position_move::Request> request{};
    if (!move_request_.Read(request) || request.data.epoch != move_epoch_.load()) return true;
    if (servo_request_.load() != ServoRequest::NONE) return true;
    const bool new_request = request.seq != move_processed_seq_;
    if (!new_request && !move_active_) return true;
    if (!MOTOR_POSITION_MOVE_OUTPUT_ENABLE || !CanExecuteMove() || IsRegisterDiagnosticsBusy()) {
        move_processed_seq_=request.seq;
        move_reason_.store("NOT_READY");
        move_request_status_.store(position_move::Status::REJECTED);
        if (move_active_) { EnterError(); return false; }
        move_status_.store(position_move::Status::REJECTED); return true;
    }
    if (move_active_ && now_us > move_deadline_us_) {
        move_reason_.store("WATCHDOG"); EnterError(); return false;
    }
    ServoPositions actual{};
    for(size_t i=0;i<MOTOR_COUNT;++i) {
        actual.counts[i]=cycle_feedback_.motors[i].position;
        if (std::abs(int(actual.counts[i])-hold_command_.motors[i].target_position) > position_move::TRACKING_LIMIT) {
            move_reason_.store("TRACKING_ERROR"); EnterError(); return false;
        }
    }
    JointAngles measured{};
    if (!JointMapper::ToJointAngles(actual, measured, position_move::FEEDBACK_COUPLING_LIMIT) ||
        !position_move::ValidGoals(actual.counts)) {
        move_reason_.store("FEEDBACK_ERROR"); EnterError(); return false;
    }
    bool restarted=false;
    if (new_request) {
        move_processed_seq_=request.seq;
        if (status==position_move::Status::STOPPED_HOLD && request.data.goals==move_trajectory_.Goal()) {
            move_request_status_.store(position_move::Status::REJECTED);
            move_reason_.store("INTERRUPTED_TARGET");
            return true; // No request ID: identical retransmission cannot re-arm an interrupted target.
        }
        if ((move_active_ || move_finished_) && request.data.goals == move_trajectory_.Goal()) {
            move_request_status_.store(position_move::Status::ACCEPTED);
            auto expected=status;
            move_status_.compare_exchange_strong(expected,move_active_ ? position_move::Status::RUNNING : position_move::Status::SETTLED);
        } else {
            position_move::Goals start{};
            bool stationary=true;
            for(size_t i=0;i<MOTOR_COUNT;++i) {
                // First MOVE captures actual pose; retarget continues the last
                // commanded pose without a jump or a stationary requirement.
                start[i]=move_active_ ? hold_command_.motors[i].target_position : actual.counts[i];
                if (!move_active_ && (std::abs(int(actual.counts[i])-hold_command_.motors[i].target_position)>5 ||
                    std::abs(int(cycle_feedback_.motors[i].velocity))>position_settlement::SETTLE_VELOCITY_LIMIT)) stationary=false;
            }
            position_move::Limiter candidate;
            if (request.timestamp_us>now_us || !stationary ||
                !candidate.Begin(start,request.data.goals,request.data.speed,now_us,
                    move_active_ ? position_move::StartSource::COMMANDED_RETARGET
                                 : position_move::StartSource::FEEDBACK)) {
                move_reason_.store("INVALID_START_OR_PATH");
                move_request_status_.store(position_move::Status::REJECTED);
                if (!move_active_) move_status_.store(position_move::Status::REJECTED);
                // Invalid replacement must not destroy the current limiter or
                // freeze an already authorized one-shot move.
            } else {
                move_trajectory_=candidate;
                move_active_=true;move_finished_=false;restarted=true;
                move_deadline_us_=now_us+move_trajectory_.DurationBudgetUs();
                ResetPositionSettlement();
                move_reason_.store("NONE");
                move_request_status_.store(position_move::Status::ACCEPTED);
                auto expected=status;
                move_status_.compare_exchange_strong(expected,position_move::Status::RUNNING);
            }
        }
    }
    if (!move_active_) return true;
    if (!restarted && !move_trajectory_.Advance(now_us)) {
        move_reason_.store("CLOCK_ERROR"); EnterError(); return false;
    }
    for(size_t i=0;i<MOTOR_COUNT;++i)
        hold_command_.motors[i].target_position=move_trajectory_.Current()[i];
    return true;
}

bool MotorInterface::GetFeedbackFrame(
    SharedSnapshotFrame<MotorFeedbackFrame>& out)
{
    return feedback_snapshot_.Read(out);
}

bool MotorInterface::GetRawEncoderSnapshot(
    MotorFeedbackFrame& out, int64_t& oldest_age_us)
{
    out = {};
    oldest_age_us = -1;

    SharedSnapshotFrame<MotorFeedbackFrame> frame{};
    if (!GetFeedbackFrame(frame))
        return false;

    const int64_t now_us = esp_timer_get_time();
    if (!ValidateFeedback(frame.data, now_us))
        return false;

    int64_t maximum_age_us = 0;
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const MotorFeedback& servo = frame.data.motors[i];
        if (servo.position < 0 || servo.position > 4095)
            return false;
        const int64_t age_us = now_us - servo.timestamp_us;
        if (age_us > maximum_age_us)
            maximum_age_us = age_us;
    }

    out = frame.data;
    oldest_age_us = maximum_age_us;
    return true;
}

bool MotorInterface::PreparePositionHold(MotorCommandFrame& hold)
{
    hold = {};

#if MOTOR_CONTROL_MODE != MOTOR_CONTROL_POSITION
    return false;
#else
    if (GetState() != MotorInterfaceState::DISARMED)
        return false;

    SharedSnapshotFrame<MotorFeedbackFrame> feedback{};
    if (!GetFeedbackFrame(feedback))
        return false;

    const int64_t now_us = esp_timer_get_time();
    if (!ValidateFeedback(feedback.data, now_us))
        return false;

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const int32_t position = feedback.data.motors[i].position;
        if (position < 0 || position > 4095)
        {
            hold = {};
            return false;
        }
        hold.motors[i].target_position = static_cast<int16_t>(position);
        hold.motors[i].target_velocity = 0;
        hold.motors[i].output = 0;
    }
    return true;
#endif
}

bool MotorInterface::PreviewPositionArm(MotorCommandFrame& hold)
{
    // Preview is read-only: capture the hold position from ONE fresh
    // feedback snapshot, rather than comparing two asynchronously sampled
    // frames with an arbitrary 4-count drift limit.
    hold = {};
#if MOTOR_CONTROL_MODE != MOTOR_CONTROL_POSITION
    return false;
#else
    if (GetState() != MotorInterfaceState::DISARMED)
        return false;

    SharedSnapshotFrame<MotorFeedbackFrame> feedback{};
    if (!GetFeedbackFrame(feedback))
    {
        ESP_LOGW(TAG, "ARM preview rejected: feedback snapshot unavailable");
        return false;
    }

    // Shared bounded entry validation (ARM/PARK/HOME).
    MotorFeedbackFrame preflight_frame{};
    const int64_t now_us = esp_timer_get_time();
    const int64_t deadline = arm_preview_pending_ ?
        arm_preview_deadline_us_ : now_us + PREFLIGHT_WAIT_US;
    if (CheckEntryFeedback(preflight_frame, deadline, "ARM") !=
        PreflightResult::READY)
        return false;
    feedback.data = preflight_frame;

    // Keep the original velocity limit. Goal, present-position and torque
    // READ verification remain mandatory before ARM completes.
    constexpr int32_t kMaxAbsSpeed = 50;
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const int32_t position = feedback.data.motors[i].position;
        const int32_t velocity = feedback.data.motors[i].velocity;
        if (position < 0 || position > 4095 ||
            velocity < -kMaxAbsSpeed || velocity > kMaxAbsSpeed)
        {
            ESP_LOGW(TAG, "ARM preview rejected: id=%u pos=%ld vel=%ld",
                     static_cast<unsigned>(motors_[i].GetID()),
                     static_cast<long>(position),
                     static_cast<long>(velocity));
            return false;
        }

        hold.motors[i].target_position = static_cast<int16_t>(position);
        hold.motors[i].target_velocity = 0;
        hold.motors[i].output = 0;
    }
    return true;
#endif
}

bool MotorInterface::PreviewPositionHome(MotorCommandFrame& home)
{
    home = {};
#if MOTOR_CONTROL_MODE != MOTOR_CONTROL_POSITION
    return false;
#else
    if (GetState() != MotorInterfaceState::ARMED)
        return false;

    SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
    if (!GetFeedbackFrame(snapshot) ||
        !ValidateFeedback(snapshot.data, esp_timer_get_time()))
        return false;

    // Require a stationary, mechanically coupled shoulder before a future
    // active Home sequence may release ID13. No servo writes here.
    constexpr int32_t kMaxAbsSpeed = 50;
    int32_t shoulder_sum = 0;
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const int32_t position = snapshot.data.motors[i].position;
        const int32_t velocity = snapshot.data.motors[i].velocity;
        if (!home_safety::CheckRawJointLimit(i, position) ||
            velocity < -kMaxAbsSpeed || velocity > kMaxAbsSpeed)
            return false;
        if (i == 1 || i == 2) shoulder_sum += position;
    }
    if (std::abs(shoulder_sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
        return false;

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        if (HOME_GOALS[i] >= 0 &&
            !home_safety::CheckRawJointLimit(i, HOME_GOALS[i]))
            return false;
        home.motors[i].target_position = HOME_GOALS[i];
        home.motors[i].target_velocity = 0;
        home.motors[i].output = 0;
    }
    return true;
#endif
}

bool MotorInterface::GetJointFeedback(
    JointAngles& actual)
{
    SharedSnapshotFrame<MotorFeedbackFrame> frame{};

    // 최신 피드백 Snapshot 조회
    if (!GetFeedbackFrame(frame))
    {
        return false;
    }

    const int64_t now_us = esp_timer_get_time();

    // 7개 서보의 유효성 및 Freshness 확인
    if (!ValidateFeedback(frame.data, now_us))
    {
        return false;
    }

    ServoPositions positions{};

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        positions.counts[i] =
            frame.data.motors[i].position;
    }

    // 7개 서보 엔코더 → 6개 실제 관절 각도
    return JointMapper::ToJointAngles(
        positions,
        actual
    );
}

void MotorInterface::MainTask(void* arg)
{
    auto* self = static_cast<MotorInterface*>(arg);
    self->MainLoop();

    self->task_handle_ = nullptr;
    vTaskDelete(nullptr);
}

void MotorInterface::MainLoop()
{
    // This ServoTask is designed for a 1 ms FreeRTOS scheduling period.
    // A 100 Hz tick would truncate pdMS_TO_TICKS(1) to zero and trigger
    // the xTaskDelayUntil(xTimeIncrement > 0) assertion at runtime.
    // Fail at build time instead of silently downsampling the control loop.
    static_assert(pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS) > 0,
                  "MotorInterface requires a nonzero FreeRTOS tick delay; set CONFIG_FREERTOS_HZ=1000");
    constexpr TickType_t kTaskPeriodTicks = pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (!task_stop_.load())
    {
#if MOTOR_PERF_LOG_ENABLE
        ++perf_.task_count;
#endif

        ProcessInterfaceFSM();

#if MOTOR_PERF_LOG_ENABLE
        UpdatePerformanceLog();
#endif

        xTaskDelayUntil(
            &last_wake_time,
            kTaskPeriodTicks
        );
    }
}


esp_err_t MotorInterface::SendRequest(
    const uint8_t* tx_buffer,
    size_t tx_len,
    TickType_t timeout_ticks)
{
    if (tx_buffer == nullptr ||
        tx_len == 0 ||
        tx_len > ST3215::MAX_PACKET_SIZE)
    {
        return ESP_ERR_INVALID_ARG;
    }

    // UART TX
    const int written = uart_write_bytes(
        uart_num_,
        tx_buffer,
        tx_len
    );

    if (written < 0 ||
        static_cast<size_t>(written) != tx_len)
    {
        return ESP_FAIL;
    }

    // Wait for UART TX completion
    return uart_wait_tx_done(
        uart_num_,
        timeout_ticks
    );
}

// --------------------------------------------------
// RX initialization
// --------------------------------------------------

void MotorInterface::BeginReceive(
    uint8_t expected_id,
    size_t expected_params_size)
{
    rx_context_ = {};

    rx_context_.expected_id = expected_id;
    rx_context_.expected_params_size = expected_params_size;

    rx_context_.start_us = esp_timer_get_time();
    rx_context_.active = true;
}

// --------------------------------------------------
// RX reset
// --------------------------------------------------

void MotorInterface::ResetReceive()
{
    rx_context_ = {};
}

// --------------------------------------------------
// UART RX polling
// --------------------------------------------------

ServoReceiveStatus MotorInterface::ReceiveResponse(ST3215Response& response, int64_t& completed_us)
{
    completed_us = 0;

    if (!rx_context_.active)
    {
        return ServoReceiveStatus::ERROR;
    }

    auto& rx = rx_context_;

    // Read as much as possible without blocking.
    while (true)
    {
        size_t target_size = 4;

        if (rx.expected_packet_size != 0)
        {
            target_size = rx.expected_packet_size;
        }

        if (rx.size >= target_size)
        {
            // First four bytes are ready.
            if (rx.expected_packet_size == 0)
            {
                if (rx.buffer[0] != 0xFF ||
                    rx.buffer[1] != 0xFF)
                {
                    ResetReceive();
                    return ServoReceiveStatus::ERROR;
                }

                if (rx.buffer[2] != rx.expected_id)
                {
                    ResetReceive();
                    return ServoReceiveStatus::ERROR;
                }

                const size_t length = rx.buffer[3];

                if (length < 2)
                {
                    ResetReceive();
                    return ServoReceiveStatus::ERROR;
                }

                const size_t packet_size = length + 4;

                if (packet_size > rx.buffer.size() ||
                    length != rx.expected_params_size + 2)
                {
                    ResetReceive();
                    return ServoReceiveStatus::ERROR;
                }

                rx.expected_packet_size = packet_size;
                continue;
            }

            // Complete packet received.
            rx.completed_us = esp_timer_get_time();

            const esp_err_t result = ST3215::ParseResponse(
                rx.buffer.data(),
                rx.size,
                rx.expected_id,
                rx.expected_params_size,
                response
            );

            completed_us = rx.completed_us;

            ResetReceive();

            if (result != ESP_OK)
            {
                return ServoReceiveStatus::ERROR;
            }

            return ServoReceiveStatus::COMPLETE;
        }

        const size_t remaining = target_size - rx.size;

        const int received = uart_read_bytes(
            uart_num_,
            rx.buffer.data() + rx.size,
            remaining,
            0
        );

        if (received < 0)
        {
            ResetReceive();
            return ServoReceiveStatus::ERROR;
        }

        if (received == 0)
        {
            if (esp_timer_get_time() - rx.start_us >=
                RESPONSE_TIMEOUT_US)
            {
                ResetReceive();
                return ServoReceiveStatus::TIMEOUT;
            }

            break;
        }

        rx.size += static_cast<size_t>(received);

    }

    return ServoReceiveStatus::WAITING;
}




void MotorInterface::RecordPositionTracking(bool force, bool terminal, bool freeze, bool events_only)
{
    const bool home = state_ == MotorInterfaceState::HOMING;
    const bool park = state_ == MotorInterfaceState::PARKING;
    tracking::Sample s{};
    if (home || park)
    {
        constexpr size_t i = tracking::Recorder::SERVO_ID - 11;
        s.operation = static_cast<uint8_t>(home ? MotorOperation::HOME : MotorOperation::PARK);
        s.phase = home ? static_cast<uint8_t>(home_phase_) : static_cast<uint8_t>(park_phase_);
        s.stage = home ? home_stage_ : park_stage_;
        s.servo_id = tracking::Recorder::SERVO_ID;
        s.final_goal = home ? HOME_GOALS[i] : PARK_GOALS[i];
        s.commanded_goal = home ? home_command_.motors[i].target_position :
                                 park_command_.motors[i].target_position;
        s.command_valid = home ? home_command_initialized_ : park_command_initialized_;
        // Per-servo last received value survives incomplete seven-servo cycles.
        // Its timestamp/validity is retained; never claim it is a fresh full frame.
        const auto fb = motors_[i].GetFeedback();
        s.present_position = fb.position; s.present_velocity = fb.velocity;
        s.present_current = fb.current; s.feedback_timestamp_us = fb.timestamp_us;
        s.feedback_valid = fb.valid;
        s.stable_count = home ? home_stable_count_ : park_stable_count_;
    }
    else if (state_ == MotorInterfaceState::DISARMING &&
             GetOperationSnapshot().operation == MotorOperation::PARK &&
             (GetOperationSnapshot().status == MotorOperationStatus::RUNNING ||
              GetOperationSnapshot().status == MotorOperationStatus::INTERRUPTED))
    {
        // PARK can fail while torque-off is being verified. Retain the last
        // PARK goals/phase, not a subsequent hold or cleared cycle command.
        const auto last = GetPositionTracking();
        if (!last.found) return;
        s = last.sample;
    }
    else return;
    s.timestamp_us = esp_timer_get_time();
    s.comm_state = static_cast<uint8_t>(comm_state_);
    s.reason = tracking_reason_; s.terminal = terminal;
    portENTER_CRITICAL(&tracking_mux_);
    tracking_.Append(s, force, freeze, events_only);
    portEXIT_CRITICAL(&tracking_mux_);
}

void MotorInterface::ChangeState(MotorInterfaceState next)
{
    if (state_ == next)
        return;

    // Any non-ARMED transition revokes session readiness, including HOME start.
    if(next != MotorInterfaceState::ARMED) session_full_home_.store(false);
    if(next == MotorInterfaceState::INIT || next == MotorInterfaceState::ERROR ||
       next == MotorInterfaceState::BOOT_RECOVERY) initialization_complete_.store(false);

    // A transition invalidates old MOVE mailboxes, including re-ARM.
    if (move_active_ || move_status_.load() == position_move::Status::ACCEPTED ||
        move_status_.load() == position_move::Status::STOP_REQUESTED ||
        move_status_.load() == position_move::Status::STOPPING ||
        move_status_.load() == position_move::Status::SETTLING ||
        move_status_.load() == position_move::Status::STOPPED_HOLD)
        move_status_.store(next == MotorInterfaceState::ERROR ?
            position_move::Status::UNKNOWN : position_move::Status::INTERRUPTED);
    move_active_ = false;
    move_finished_ = false;
    move_epoch_.fetch_add(1);
    ResetPositionSettlement();
    const bool tracking_exit = state_ == MotorInterfaceState::HOMING ||
        state_ == MotorInterfaceState::PARKING ||
        (state_ == MotorInterfaceState::DISARMING &&
         GetOperationSnapshot().operation == MotorOperation::PARK &&
         (GetOperationSnapshot().status == MotorOperationStatus::RUNNING ||
          GetOperationSnapshot().status == MotorOperationStatus::INTERRUPTED));
    if (tracking_exit)
    {
        const bool fault = next == MotorInterfaceState::ERROR || next == MotorInterfaceState::FAULT_HOLD;
        if (fault && tracking_reason_ == tracking::Reason::NONE)
            tracking_reason_ = next == MotorInterfaceState::ERROR ?
                tracking::Reason::ERROR_TRANSITION : tracking::Reason::FAULT_HOLD;
        const bool park_disarming = state_ == MotorInterfaceState::PARKING &&
            next == MotorInterfaceState::DISARMING && !park_stop_pending_;
        const bool completed = (state_ == MotorInterfaceState::HOMING &&
            next == MotorInterfaceState::ARMED && GetOperationSnapshot().status == MotorOperationStatus::RUNNING) ||
            (state_ == MotorInterfaceState::DISARMING && next == MotorInterfaceState::DISARMED &&
             GetOperationSnapshot().status == MotorOperationStatus::RUNNING);
        if (!park_disarming && !fault && !completed && tracking_reason_ == tracking::Reason::NONE)
            tracking_reason_ = tracking::Reason::OPERATOR_ABORT;
        RecordPositionTracking(true, !park_disarming, fault);
    }

    // Publish a separate operation result without changing motor behavior.
    // PARK completes only after DISARMING verifies all servo torque is OFF.
    const auto operation = GetOperationSnapshot();
    if (next == MotorInterfaceState::PARKING)
        SetOperationSnapshot(MotorOperation::PARK, MotorOperationStatus::RUNNING);
    else if (state_ == MotorInterfaceState::PARKING &&
             next == MotorInterfaceState::DISARMING && park_stop_pending_)
        SetOperationSnapshot(MotorOperation::PARK, MotorOperationStatus::INTERRUPTED);
    else if (state_ == MotorInterfaceState::DISARMING &&
             next == MotorInterfaceState::DISARMED &&
             operation.operation == MotorOperation::PARK &&
             operation.status == MotorOperationStatus::RUNNING)
        SetOperationSnapshot(MotorOperation::PARK, MotorOperationStatus::COMPLETED);
    else if (next == MotorInterfaceState::HOMING)
        SetOperationSnapshot(MotorOperation::HOME, MotorOperationStatus::RUNNING);
    else if (state_ == MotorInterfaceState::HOMING &&
             next == MotorInterfaceState::ARMED &&
             operation.operation == MotorOperation::HOME &&
             operation.status == MotorOperationStatus::RUNNING)
        SetOperationSnapshot(MotorOperation::HOME, MotorOperationStatus::COMPLETED);
    else if (state_ == MotorInterfaceState::HOMING &&
             next == MotorInterfaceState::DISARMING && home_stop_pending_)
        SetOperationSnapshot(MotorOperation::HOME, MotorOperationStatus::INTERRUPTED);
    else if (next == MotorInterfaceState::ERROR &&
             operation.operation == MotorOperation::HOME &&
             (operation.status == MotorOperationStatus::RUNNING ||
              operation.status == MotorOperationStatus::INTERRUPTED))
        SetOperationSnapshot(MotorOperation::HOME, MotorOperationStatus::FAILED);
    else if (next == MotorInterfaceState::ERROR &&
             operation.operation == MotorOperation::PARK &&
             (operation.status == MotorOperationStatus::RUNNING ||
              operation.status == MotorOperationStatus::INTERRUPTED))
        SetOperationSnapshot(MotorOperation::PARK, MotorOperationStatus::FAILED);

    ExitState(state_);
    state_ = next;
    state_public_.store(next);
    EnterState(next);
}

void MotorInterface::EnterState(MotorInterfaceState state)
{
    if (state == MotorInterfaceState::HOMING || state == MotorInterfaceState::PARKING)
    {
        portENTER_CRITICAL(&tracking_mux_);
        tracking_.Start(true); // O(1) bank selection; preserve most recent fault bank.
        portEXIT_CRITICAL(&tracking_mux_);
        tracking_reason_ = tracking::Reason::NONE;
    }
    switch (state)
    {
        case MotorInterfaceState::INIT:
            // No stale command may survive a diagnostic recovery scan.
            servo_request_.store(ServoRequest::NONE);
            init_state_ = MotorInitState::START;
            init_motor_index_ = 0;
            init_scan_pass_ = 0;
            init_torque_on_mask_ = 0;
            init_mode_mismatch_mask_ = 0;
            init_first_torque_mask_ = 0;
            init_first_mode_mask_ = 0;
            boot_scan_verified_.store(false);
            boot_torque_on_mask_public_.store(0);
            boot_mode_mismatch_mask_public_.store(0);
            output_inhibit_ = true;
            command_valid_ = false;
            control_valid_ = false;
            init_mismatch_count_ = 0;
            init_torque_on_count_ = 0;
            ResetPID();
            break;
        case MotorInterfaceState::BOOT_RECOVERY:
            // External servos may still have torque enabled after MCU reset.
            // Do not write new positions, re-arm or automatically cut torque.
            torque_off_verified_ = false;
            torque_off_public_.store(false);
            output_inhibit_ = true;
            command_valid_ = false;
            control_valid_ = false;
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
            break;
        case MotorInterfaceState::READY:
            torque_off_public_.store(false);
            output_inhibit_ = true;
            torque_index_ = 0;
            torque_busy_ = false;
            torque_off_verified_ = false;
            break;
        case MotorInterfaceState::DISARMED:
            arm_preview_pending_ = false;
            arm_preview_deadline_us_ = 0;
            arm_preview_last_check_us_ = 0;
            park_stop_pending_ = false;
            hold_command_ = {};
            output_inhibit_ = true;
            command_valid_ = false;
            control_valid_ = false;
            cycle_command_ = {};
            ResetPID();
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
            break;
        case MotorInterfaceState::ARMING:
            torque_off_verified_ = false;
            torque_off_public_.store(false);
            output_inhibit_ = true;
            ResetPID();
            arm_phase_ = ArmPhase::WRITE_HOLD;
            arm_index_ = 0;
            arm_busy_ = false;
            arm_stop_pending_ = false;
            arm_start_us_ = esp_timer_get_time();
            torque_index_ = 0;
            torque_busy_ = false;
            break;
        case MotorInterfaceState::ARMED:
            ResetPID();
            control_valid_ = false;
            command_valid_ = false;
            output_inhibit_ = true;
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
            break;
        case MotorInterfaceState::FAULT_HOLD:
            // Captured hold_command_ is maintained, but normal MOVE and
            // HOME remain unavailable. No torque write or EEPROM change.
            output_inhibit_ = true;
            fault_hold_stable_cycles_ = 0;
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
            break;
        case MotorInterfaceState::PARKING:
            park_stop_pending_ = false;
            park_command_ = {};
            park_last_valid_feedback_ = {};
            park_command_initialized_ = false;
            park_goal_busy_ = false;
            park_torque_verified_ = 0;
            park_seed_pending_ = false;
            park_completed_stages_ = 0;
            park_first_tx_logged_ = false;
            park_stall_.Reset();
            park_last_goal_us_ = 0;
            output_inhibit_ = true;
            park_phase_ = ParkPhase::PREPARE;
            park_start_us_ = esp_timer_get_time();
            park_preflight_deadline_us_ = park_start_us_ + PREFLIGHT_WAIT_US;
            park_stable_count_ = 0;
            park_stage_ = 0;
            park_busy_ = false;
            ChangeCommState(MotorCommState::IDLE);
            break;
        case MotorInterfaceState::HOMING:
            home_scope_active_ = home_scope_requested_.load();
            home_abort_hold_pending_ = false;
            home_phase_ = HomePhase::PREPARE;
            home_progress_snapshot_.store(1u); // PREPARE, stage 0
            home_command_ = {};
            home_command_initialized_ = false;
            home_busy_ = false;
            park_busy_ = false; // PollParkShoulder transaction helper
            home_stop_pending_ = false;
            // ARMING has verified torque ON for all 7 before entering ARMED.
            // Historical command confirmation, NOT a live torque sensor.
            home_id13_verified_.store(HomeId13Verified::ON);
            home_stage_ = 0;
            home_stable_count_ = 0;
            home_shoulder_goal_ = 0;
            home_start_us_ = esp_timer_get_time();
            home_preflight_deadline_us_ = home_start_us_ + PREFLIGHT_WAIT_US;
            home_shoulder_settle_us_ = 0;
            home_last_goal_us_ = 0;
            home_watchdog_phase_ = HomePhase::PREPARE;
            home_watchdog_stage_ = 0;
            home_watchdog_start_us_ = home_start_us_;
            output_inhibit_ = true;
            ChangeCommState(MotorCommState::IDLE);
            break;
        case MotorInterfaceState::DISARMING:
            torque_off_verified_ = false;
            torque_off_public_.store(false);
            output_inhibit_ = true;
            ResetPID();
            torque_index_ = 0;
            torque_busy_ = false;
            break;
        case MotorInterfaceState::ERROR:
            torque_off_public_.store(false);
            output_inhibit_ = true;
            torque_off_verified_ = false;
            command_valid_ = false;
            control_valid_ = false;
            cycle_command_ = {};
            ResetPID();
            break;
    }
    if (state == MotorInterfaceState::HOMING || state == MotorInterfaceState::PARKING)
        RecordPositionTracking(true);
}

void MotorInterface::ExitState(MotorInterfaceState state)
{
    if (state == MotorInterfaceState::ARMED)
        output_inhibit_ = true;
}

void MotorInterface::ChangeCommState(MotorCommState next)
{
    if (comm_state_ == next)
        return;

    ExitCommState(comm_state_);
    comm_state_ = next;
    EnterCommState(next);
}

void MotorInterface::EnterCommState(MotorCommState state)
{
    // Only on transition: avoid restarting the receive/recovery timers per poll.
    if (state == MotorCommState::RX_RECOVERY)
    {
        rx_cleanup_only_ = false; // All existing recovery entries are failures by default.
        rx_recovery_start_us_ = esp_timer_get_time();
        output_inhibit_ = true;
    }
}

void MotorInterface::ExitCommState(MotorCommState state)
{
    if (state == MotorCommState::WAIT_RESPONSE)
        ResetReceive();
}

const char* MotorInterface::RequestHardwareCalibration(uint8_t id, bool approved, uint32_t& sequence)
{
    sequence = 0;
    if (!hardware_calibration::MaintenanceImage) return "TEST_DISABLED";
    if (!approved || !hardware_calibration::ValidID(id)) return "REJECTED";
    if (GetState() != MotorInterfaceState::DISARMED || !IsTorqueOffVerified()) return "NOT_ALLOWED";
    if (hardware_calibration_consumed_.load()) return "ALREADY_ATTEMPTED";
    if (register_diagnostic_busy_.load() || IsPositionMoveBusy() || servo_request_.load() != ServoRequest::NONE)
        return "BUSY";
    bool expected = false;
    if (!hardware_calibration_busy_.compare_exchange_strong(expected, true)) return "BUSY";
    hardware_calibration::Snapshot pending{};
    pending.id = id; pending.sequence = sequence = ++hardware_calibration_sequence_;
    pending.status = "ACCEPTED"; pending.active = true; pending.requested_us = esp_timer_get_time();
    hardware_calibration_snapshot_.Write(pending);
    hardware_calibration_request_.store(id);
    return "ACCEPTED";
}

bool MotorInterface::ProcessHardwareCalibration()
{
    if (!hardware_calibration_busy_.load()) return false;
    // CommandTask reserves busy before publishing Snapshot/mailbox. Do not poll
    // an old Trial or read a half-published request during that small interval.
    if (!hardware_calibration_request_.load() && !hardware_calibration_trial_.Active()) return false;
    const auto now = esp_timer_get_time();
    auto pending = GetHardwareCalibration();
    hardware_calibration::Admission d{};
    d.valid=true; d.motor_state=static_cast<int>(state_);
    d.torque_off_verified=torque_off_verified_; d.comm_state=static_cast<int>(comm_state_);
    d.current_motor_index=current_motor_index_; d.parameter_result=static_cast<int>(parameter_fsm_.GetResult());
    d.register_diagnostic_busy=register_diagnostic_busy_.load();
    d.servo_request=static_cast<int>(servo_request_.load()); d.arm_preview_pending=arm_preview_pending_;
    d.trial_active=hardware_calibration_trial_.Active(); d.trial_consumed=hardware_calibration_trial_.Consumed();
    pending.admission=d; pending.evaluated_us=now;
    const char* rejection = nullptr;
    if (state_ != MotorInterfaceState::DISARMED) rejection="STATE_CHANGED";
    else if (!d.torque_off_verified) rejection="TORQUE_OFF_NOT_VERIFIED";
    else if (d.servo_request != static_cast<int>(ServoRequest::NONE)) rejection="CONTROL_REQUEST_PENDING";
    else if (d.arm_preview_pending) rejection="ARM_PREVIEW_PENDING";
    const bool allowed = rejection == nullptr;
    // load, not exchange: keep the approved mailbox until ownership is acquired.
    const auto id = hardware_calibration_request_.load();
    if (id) {
        if (!rejection && d.register_diagnostic_busy) rejection="REGISTER_DIAGNOSTIC_BUSY";
        if (!rejection && parameter_fsm_.GetResult()==ST3215ParameterFSM::Result::BUSY) rejection="PARAMETER_BUSY";
        if (!rejection && (d.trial_active || d.trial_consumed)) rejection="TRIAL_STATE_INVALID";
        if (!rejection && now-pending.requested_us >= hardware_calibration::UART_ACQUIRE_TIMEOUT_US)
            rejection="UART_ACQUIRE_TIMEOUT";
        if (!rejection && comm_state_ != MotorCommState::IDLE) {
            pending.status="WAIT_UART"; pending.reason="COMM_NOT_IDLE";
            hardware_calibration_snapshot_.Write(pending);
            // Fall through to StateDisarmed: it must finish the existing READ/recovery.
            // ProcessCommunicationFSM returns on IDLE; next iteration checks us first.
            return false;
        }
        if (!rejection && !hardware_calibration_trial_.Begin(id,pending.sequence,now,true,allowed))
            rejection="TRIAL_STATE_INVALID";
        if (rejection) {
            pending.active=false; pending.status="REJECTED"; pending.reason=rejection; pending.completed_us=now;
            hardware_calibration_snapshot_.Write(pending);
            hardware_calibration_request_.store(0); hardware_calibration_busy_.store(false);
            return false;
        }
        hardware_calibration_request_.store(0);
        pending.uart_acquired_us=now; pending.execution_started_us=now;
    }
    hardware_calibration_trial_.Poll(parameter_fsm_, now, allowed);
    auto result = hardware_calibration_trial_.Get();
    // Trial timeout starts at Begin; public request time remains the original ACK time.
    result.requested_us=pending.requested_us;
    result.uart_acquired_us=pending.uart_acquired_us;
    result.execution_started_us=pending.execution_started_us;
    result.evaluated_us=now; result.admission=d;
    hardware_calibration_snapshot_.Write(result);
    hardware_calibration_consumed_.store(hardware_calibration_trial_.Consumed());
    if (!result.active) {
        if (result.write.tx_attempted) {
            // Prior torque verification no longer describes this changed coordinate system.
            torque_off_verified_ = false; torque_off_public_.store(false);
        }
        ChangeCommState(MotorCommState::RX_RECOVERY); // drain late replies before normal READ traffic
        // Only positively verified completion is a normal ownership return.
        // Failed/uncertain transactions retain the existing error recovery policy.
        rx_cleanup_only_ = std::strcmp(result.status, "POST_VERIFIED") == 0;
        hardware_calibration_busy_.store(false);
    }
    return true; // exclusive ParameterFSM ownership; no other UART work this iteration
}

servo_diagnostics::Status MotorInterface::RequestRegisterDiagnostics(uint8_t id, uint32_t& sequence)
{
    using servo_diagnostics::Status;
    sequence = 0;
    if (hardware_calibration_busy_.load()) return Status::BUSY;
    if (id < 11 || id > 17) return Status::NOT_ALLOWED;
    const auto state = GetState();
    if (state == MotorInterfaceState::HOMING || state == MotorInterfaceState::PARKING)
        return Status::BUSY; // Never borrow a motion-stage UART slot.
    if (!((state == MotorInterfaceState::DISARMED && IsTorqueOffVerified()) ||
          state == MotorInterfaceState::ARMED || state == MotorInterfaceState::ERROR))
        return Status::NOT_ALLOWED;
    if (IsPositionMoveBusy() || servo_request_.load() != ServoRequest::NONE) return Status::BUSY;
    bool expected = false;
    if (!register_diagnostic_busy_.compare_exchange_strong(expected, true)) return Status::BUSY;
    servo_diagnostics::Snapshot pending{};
    pending.id = id; pending.status = Status::ACCEPTED;
    pending.sequence = sequence = ++register_diagnostic_sequence_;
    pending.requested_us = esp_timer_get_time();
    register_diagnostic_snapshot_.Write(pending);
    register_diagnostic_request_.store(id); // publish after snapshot initialization
    return Status::ACCEPTED;
}

bool MotorInterface::ProcessRegisterDiagnostics()
{
    using servo_diagnostics::Status;
    // ERROR normally has no communication pump. Finish only the existing RX
    // recovery drain after a failed diagnostic; never resume control/feedback IO.
    if (state_ == MotorInterfaceState::ERROR && comm_state_ == MotorCommState::RX_RECOVERY &&
        parameter_fsm_.GetResult() != ST3215ParameterFSM::Result::BUSY) {
        CommRxRecovery();
        // HandleCommunicationFailure deliberately does nothing in ERROR.
        // The existing drain has completed; release only its UART slot,
        // retaining ERROR/output inhibition and all safety flags.
        if (comm_state_ == MotorCommState::RX_RECOVERY &&
            esp_timer_get_time() - rx_recovery_start_us_ >= RX_RECOVERY_US) {
            ResetReceive();
            ChangeCommState(MotorCommState::IDLE);
        }
        return true;
    }
    const uint8_t id = register_diagnostic_request_.exchange(0);
    const bool moving = state_ == MotorInterfaceState::HOMING || state_ == MotorInterfaceState::PARKING;
    const bool allowed = (state_ == MotorInterfaceState::DISARMED && torque_off_verified_) ||
        state_ == MotorInterfaceState::ARMED || state_ == MotorInterfaceState::ERROR;
    if (id) {
        auto pending = GetRegisterDiagnostics();
        if (!allowed || arm_preview_pending_ || servo_request_.load() != ServoRequest::NONE ||
            comm_state_ != MotorCommState::IDLE || parameter_fsm_.GetResult() == ST3215ParameterFSM::Result::BUSY) {
            pending.status = (allowed || moving) ? Status::BUSY : Status::NOT_ALLOWED;
            pending.reason = (allowed || moving) ? "UART_OR_CONTROL_BUSY" : "STATE_OR_TORQUE_NOT_ALLOWED";
            pending.completed_us = esp_timer_get_time();
            register_diagnostic_snapshot_.Write(pending);
            register_diagnostic_busy_.store(false);
            return false;
        }
        register_diagnostic_reader_.Begin(id, pending.sequence, pending.requested_us);
    }
    if (!register_diagnostic_reader_.Active()) return false;
    const bool owns_uart = register_diagnostic_reader_.Poll(parameter_fsm_, esp_timer_get_time(),
        allowed, comm_state_ == MotorCommState::IDLE,
        arm_preview_pending_ || servo_request_.load() != ServoRequest::NONE);
    register_diagnostic_snapshot_.Write(register_diagnostic_reader_.Get());
    if (!register_diagnostic_reader_.Active()) {
        // Existing recovery drain prevents a late raw reply being mistaken for
        // feedback/ARM verification. It retains the existing error policy.
        if (register_diagnostic_reader_.NeedsRecovery()) ChangeCommState(MotorCommState::RX_RECOVERY);
        register_diagnostic_busy_.store(false);
    }
    return owns_uart;
}

void MotorInterface::ProcessInterfaceFSM()
{
    if (ProcessHardwareCalibration()) return;
    if (ProcessRegisterDiagnostics()) return;
    switch (state_)
    {
        case MotorInterfaceState::INIT: StateInit(); break;
        case MotorInterfaceState::READY: StateReady(); break;
        case MotorInterfaceState::DISARMED: StateDisarmed(); break;
        case MotorInterfaceState::BOOT_RECOVERY: StateBootRecovery(); break;
        case MotorInterfaceState::ARMING: StateArming(); break;
        case MotorInterfaceState::ARMED: StateArmed(); break;
        case MotorInterfaceState::PARKING: StateParking(); break;
        case MotorInterfaceState::HOMING: StateHoming(); break;
        case MotorInterfaceState::FAULT_HOLD: StateFaultHold(); break;
        case MotorInterfaceState::DISARMING: StateDisarming(); break;
        case MotorInterfaceState::ERROR: StateError(); break;
    }
}

void MotorInterface::StateInit()
{
    ProcessMotorInitialization();

    if (state_ != MotorInterfaceState::INIT ||
        init_state_ != MotorInitState::COMPLETE)
    {
        return;
    }

    ESP_LOGI(
        TAG,
        "INIT diagnosis complete: mismatches=%u",
        static_cast<unsigned>(init_mismatch_count_)
    );

    ESP_LOGI(TAG, "INIT torque ON count=%u",
             static_cast<unsigned>(init_torque_on_count_));
    ESP_LOGI(TAG, "INIT double scan verified: torque_on_mask=0x%02X mode_mismatch_mask=0x%02X",
             static_cast<unsigned>(init_torque_on_mask_),
             static_cast<unsigned>(init_mode_mismatch_mask_));

    // Prioritize detection of retained torque over operating-mode mismatch.
    // Never force EEPROM writes or falsely label the arm DISARMED.
    if (init_torque_on_count_ != 0)
    {
        boot_recheck_mode_after_off_ = true;
        ESP_LOGW(TAG,
                 "BOOT_RECOVERY: torque ON=%u/7, mode mismatches=%u; "
                 "support arm, then use T=215 cmd=0",
                 static_cast<unsigned>(init_torque_on_count_),
                 static_cast<unsigned>(init_mismatch_count_));
        ChangeCommState(MotorCommState::IDLE);
        current_motor_index_ = 0;
        ChangeState(MotorInterfaceState::BOOT_RECOVERY);
        return;
    }
    if (init_mismatch_count_ != 0)
    {
        ESP_LOGW(TAG, "INIT rejected: operating mode mismatch with torque OFF");
        EnterError();
        return;
    }

    ChangeCommState(MotorCommState::IDLE);
    current_motor_index_ = 0;
    initialization_complete_.store(boot_scan_verified_.load() &&
        init_torque_on_mask_ == 0 && init_mode_mismatch_mask_ == 0);
    ChangeState(MotorInterfaceState::READY);
}

bool MotorInterface::PollTorque(bool enabled, bool verify_only)
{
    if (torque_index_ >= MOTOR_COUNT)
        return true;
    if (!torque_busy_)
    {
        const uint8_t id = motors_[torque_index_].GetID();
        const esp_err_t ret = verify_only ?
            parameter_fsm_.VerifyTorqueEnable(id, enabled) :
            parameter_fsm_.SetTorqueEnable(id, enabled);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Torque transaction request failed id=%u", static_cast<unsigned>(id));
            if (state_ == MotorInterfaceState::ARMING)
                ChangeState(MotorInterfaceState::DISARMING);
            else
                EnterError();
            return false;
        }
        torque_busy_ = true;
    }
    const auto result = parameter_fsm_.Poll();
    if (result == ST3215ParameterFSM::Result::FAILED)
    {
        ESP_LOGE(TAG, "Torque verification failed id=%u err=%s",
                 static_cast<unsigned>(parameter_fsm_.GetServoID()),
                 esp_err_to_name(parameter_fsm_.GetError()));
        if (state_ == MotorInterfaceState::ARMING)
            ChangeState(MotorInterfaceState::DISARMING);
        else
            EnterError();
        return false;
    }
    if (result == ST3215ParameterFSM::Result::SUCCESS)
    {
        torque_busy_ = false;
        ++torque_index_;
    }
    return torque_index_ >= MOTOR_COUNT;
}

void MotorInterface::StateReady()
{
    // No automatic torque OFF at boot: first verify all seven are OFF by READ.
    if (PollTorque(false, true))
    {
        torque_off_verified_ = true;
        torque_off_public_.store(true);
        ChangeState(MotorInterfaceState::DISARMED);
    }
}

void MotorInterface::StateBootRecovery()
{
    // Never silently switch off torque on MCU reboot: an unsupported arm
    // could fall. Host must explicitly authorize no-park torque release.
    if (comm_state_ == MotorCommState::IDLE &&
        servo_request_.exchange(ServoRequest::NONE) == ServoRequest::OFF)
    {
        ESP_LOGW(TAG, "BOOT_RECOVERY explicit torque OFF requested");
        ChangeState(MotorInterfaceState::DISARMING);
        return;
    }
    UpdateCommunicationError();
    ProcessCommunicationFSM();  // feedback only, no position output
}

void MotorInterface::StateDisarmed()
{
    // Only advance ARM preflight when UART has no active transaction.
    // Continue periodic feedback polling while preflight is pending.
    if (comm_state_ == MotorCommState::IDLE)
    {
        const ServoRequest req = servo_request_.exchange(ServoRequest::NONE);
        if (req == ServoRequest::OFF)
        {
            // OFF in DISARMED cancels a pending ARM without writing torque.
            arm_preview_pending_ = false;
            ESP_LOGI(TAG, "ARM preview cancelled by OFF request");
        }
        else if (req == ServoRequest::ON)
        {
            if (IsHardwareCalibrationBlocked()) return;
#if MOTOR_TORQUE_WRITE_ENABLE
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
            if (torque_off_verified_)
            {
                arm_preview_pending_ = true;
                arm_preview_deadline_us_ =
                    esp_timer_get_time() + ARM_PREVIEW_WAIT_US;
                arm_preview_last_check_us_ = 0;
            }
            else
                ESP_LOGW(TAG, "ARM rejected: torque OFF not verified");
#else
            SharedSnapshotFrame<MotorCommandFrame> cmd{};
            SharedSnapshotFrame<MotorFeedbackFrame> fb{};
            const int64_t now = esp_timer_get_time();
            if (torque_off_verified_ &&
                command_snapshot_.Read(cmd) && ValidateCommand(cmd, now) &&
                feedback_snapshot_.Read(fb) && ValidateFeedback(fb.data, now))
            {
                ChangeState(MotorInterfaceState::ARMING);
                return;
            }
            ESP_LOGW(TAG, "ARM rejected: invalid command, feedback or torque OFF");
#endif
#else
            ESP_LOGW(TAG, "ARM rejected: MOTOR_TORQUE_WRITE_ENABLE=0");
#endif
        }

#if MOTOR_TORQUE_WRITE_ENABLE && MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
        if (arm_preview_pending_)
        {
            const int64_t now = esp_timer_get_time();
            if (!torque_off_verified_)
            {
                ESP_LOGW(TAG, "ARM rejected: torque OFF verification lost");
                arm_preview_pending_ = false;
            }
            else if (now >= arm_preview_deadline_us_)
            {
                ESP_LOGW(TAG, "ARM rejected: no fresh stationary pose within %lld us",
                         static_cast<long long>(ARM_PREVIEW_WAIT_US));
                arm_preview_pending_ = false;
            }
            else if (arm_preview_last_check_us_ == 0 ||
                     now - arm_preview_last_check_us_ >= ARM_PREVIEW_RECHECK_US)
            {
                arm_preview_last_check_us_ = now;
                MotorCommandFrame hold{};
                if (PreviewPositionArm(hold))
                {
                    arm_preview_pending_ = false;
                    hold_command_ = hold;
                    ChangeState(MotorInterfaceState::ARMING);
                    return;
                }
            }
        }
#endif
    }
    UpdateCommunicationError();
    ProcessCommunicationFSM();
}

bool MotorInterface::PollArmPositionChecks()
{
    if (arm_index_ >= MOTOR_COUNT) return true;
    const uint8_t id = motors_[arm_index_].GetID();
    const uint16_t goal =
        static_cast<uint16_t>(hold_command_.motors[arm_index_].target_position);
    if (!arm_busy_)
    {
        esp_err_t err = ESP_ERR_INVALID_STATE;
        if (arm_phase_ == ArmPhase::WRITE_HOLD)
            err = parameter_fsm_.SetGoalPosition(id, goal);
        else if (arm_phase_ == ArmPhase::VERIFY_HOLD)
            err = parameter_fsm_.VerifyGoalPosition(id, goal);
        else if (arm_phase_ == ArmPhase::VERIFY_POSE)
            err = parameter_fsm_.VerifyPresentPosition(id, goal);
        if (err != ESP_OK)
        {
            ChangeState(MotorInterfaceState::DISARMING);
            return false;
        }
        arm_busy_ = true;
    }
    const auto result = parameter_fsm_.Poll();
    if (result == ST3215ParameterFSM::Result::FAILED)
    {
        ESP_LOGE(TAG, "ARM goal/pose verification failed servo=%u", id);
        ChangeState(MotorInterfaceState::DISARMING);
        return false;
    }
    if (result == ST3215ParameterFSM::Result::SUCCESS)
    {
        arm_busy_ = false;
        ++arm_index_;
    }
    return arm_index_ >= MOTOR_COUNT;
}

void MotorInterface::StateArming()
{
#if MOTOR_TORQUE_WRITE_ENABLE
    if (esp_timer_get_time() - arm_start_us_ > ARM_TIMEOUT_US)
    {
        ESP_LOGE(TAG, "ARM timeout: torque may be partially enabled");
        // If an existing parameter transaction is in flight, it is unsafe
        // to hand UART1 to rollback while its response remains outstanding.
        // Report ERROR rather than asserting a successful torque release.
        if (arm_busy_ || torque_busy_)
            EnterError();
        else
            ChangeState(MotorInterfaceState::DISARMING);
        return;
    }
    if (servo_request_.exchange(ServoRequest::NONE) == ServoRequest::OFF)
        arm_stop_pending_ = true;

    if (arm_stop_pending_)
    {
        // Never hand UART1 to DISARMING while an ARM transaction is in flight.
        // Finish its current readback, then attempt all-servo OFF rollback.
        if (arm_busy_ || torque_busy_)
        {
            const auto result = parameter_fsm_.Poll();
            if (result == ST3215ParameterFSM::Result::BUSY)
                return;
            if (result == ST3215ParameterFSM::Result::FAILED)
            {
                ESP_LOGE(TAG, "ARM cancellation transaction failed; torque unknown");
                EnterError();
                return;
            }
            arm_busy_ = false;
            torque_busy_ = false;
        }
        ChangeState(MotorInterfaceState::DISARMING);
        return;
    }
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    if (arm_phase_ != ArmPhase::TORQUE)
    {
        if (!PollArmPositionChecks() ||
            state_ != MotorInterfaceState::ARMING) return;
        arm_index_ = 0;
        arm_busy_ = false;
        if (arm_phase_ == ArmPhase::WRITE_HOLD)
            arm_phase_ = ArmPhase::VERIFY_HOLD;
        else if (arm_phase_ == ArmPhase::VERIFY_HOLD)
            arm_phase_ = ArmPhase::VERIFY_POSE;
        else
            arm_phase_ = ArmPhase::TORQUE;
        return;
    }
#endif
    if (PollTorque(true, false))
    {
        torque_off_verified_ = false;
        torque_off_public_.store(false);
        ESP_LOGI(TAG, "Servo ON verified (all 7)");
        ChangeState(MotorInterfaceState::ARMED);
    }
#else
    EnterError();
#endif
}

bool MotorInterface::UpdateParkStallCompensation(int64_t now_us)
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    if (park_stage_ != 1) return true;
    const int32_t target = ParkStageGoal(3);
    const auto& fb = cycle_feedback_.motors[3];
    const bool corridor = MOTOR_PARK_STALL_COMPENSATION_RANGE_VERIFIED &&
        home_safety::CheckRawJointLimit(3, target - park_stall::OFFSET) &&
        home_safety::CheckRawJointLimit(3, target + park_stall::OFFSET);
    const auto event = park_stall_.Update(target, park_command_.motors[3].target_position,
        fb.position, fb.velocity, fb.timestamp_us, now_us,
        ValidateFeedback(cycle_feedback_, now_us), corridor);
    // Sparse transition/failure diagnostics complement T232's existing
    // position/velocity/TX/feedback fields; final_goal keeps its original meaning.
    if (event != park_stall::Event::NONE) {
        ESP_LOGW(TAG, "PARK ID14 compensation event=%u phase=%s used=%u "
            "stage_goal=%ld boost_goal=%d phase_elapsed_us=%lld reason=%s "
            "actual=%d velocity=%d feedback_us=%lld age_us=%lld",
            static_cast<unsigned>(event), park_stall_.Phase(),
            static_cast<unsigned>(park_stall_.Used()), static_cast<long>(target),
            park_stall_.BoostGoal(), static_cast<long long>(park_stall_.PhaseElapsedUs(now_us)),
            park_stall_.Reason(), static_cast<int>(fb.position), static_cast<int>(fb.velocity),
            static_cast<long long>(fb.timestamp_us), static_cast<long long>(now_us - fb.timestamp_us));
    }
    if (event == park_stall::Event::FAILED) {
        ESP_LOGE(TAG, "PARK ID14 compensation failed: %s", park_stall_.Reason());
        EnterError(); return false;
    }
    if (event == park_stall::Event::BLOCKED)
        ESP_LOGW(TAG, "PARK ID14 stall detected; compensation blocked: unverified target +/-5 corridor (target=%ld)", static_cast<long>(target));
    if (event == park_stall::Event::BOOST || event == park_stall::Event::RESTORE) {
        ResetPositionSettlement();
        ESP_LOGW(TAG, "PARK ID14 compensation %s goal=%d actual=%d; original=%ld",
            event == park_stall::Event::BOOST ? "BOOST" : "RESTORE",
            park_stall_.Goal(target), static_cast<int>(fb.position), static_cast<long>(target));
    }
#else
    (void)now_us;
#endif
    return true;
}

int16_t MotorInterface::ParkStageGoal(size_t index) const
{
    return park_stage_ == 1 && index == 3 ? PARK_ELBOW_INTERMEDIATE : PARK_GOALS[index];
}

bool MotorInterface::IsParkStageServo(size_t index) const
{
    // Move in stages rather than sweeping all joints together:
    // base + paired shoulder, elbow clearance, wrist, roll, gripper, elbow final.
    switch (park_stage_)
    {
        case 0: return index == 0 || index == 1 || index == 2;
        case 1: return index == 3;
        case 2: return index == 4;
        case 3: return index == 5;
        case 4: return index == 6;
        case 5: return index == 3;
        default: return false;
    }
}

bool MotorInterface::PollParkShoulder(bool enabled)
{
    if (!park_busy_)
    {
        if (parameter_fsm_.SetTorqueEnable(13, enabled) != ESP_OK)
        {
            EnterError();
            return false;
        }
        park_busy_ = true;
    }
    auto result = parameter_fsm_.Poll();
    if (result == ST3215ParameterFSM::Result::FAILED)
    {
        EnterError();
        return false;
    }
    if (result == ST3215ParameterFSM::Result::SUCCESS)
    {
        park_busy_ = false;
        return true;
    }
    return false;
}

void MotorInterface::StateArmed()
{
    if (comm_state_ == MotorCommState::IDLE)
    {
        const ServoRequest request = servo_request_.exchange(ServoRequest::NONE);
        if (request == ServoRequest::OFF)
        {
            ChangeState(MotorInterfaceState::DISARMING);
            return;
        }
        if (request == ServoRequest::FAULT_HOLD_TEST)
        {
            SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
            const int64_t now_us = esp_timer_get_time();
            bool valid = GetFeedbackFrame(snapshot) &&
                ValidateFeedback(snapshot.data, now_us);
            if (valid)
            {
                const int32_t sum = snapshot.data.motors[1].position +
                    snapshot.data.motors[2].position;
                if (std::abs(sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
                    valid = false;
                for (size_t i = 0; i < MOTOR_COUNT && valid; ++i)
                {
                    const auto& fb = snapshot.data.motors[i];
                    if (fb.position < 0 || fb.position > 4095 ||
                        std::abs(static_cast<int32_t>(fb.velocity)) > 50)
                        valid = false;
                }
            }
            if (!valid)
            {
                fault_hold_status_.store(FaultHoldStatus::FAILED);
                return;
            }
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                hold_command_.motors[i].target_position = snapshot.data.motors[i].position;
                hold_command_.motors[i].target_velocity = 0;
                hold_command_.motors[i].output = 0;
            }
            fault_hold_target_snapshot_.Write(hold_command_);
            fault_hold_bench_test_ = true;
            ChangeState(MotorInterfaceState::FAULT_HOLD);
            ESP_LOGW(TAG, "Supervised simulated fault: current-pose FAULT_HOLD");
            return;
        }
        if (request == ServoRequest::HOLD_TEST)
        {
            SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
            const int64_t now_us = esp_timer_get_time();
            bool valid = GetFeedbackFrame(snapshot) &&
                ValidateFeedback(snapshot.data, now_us);
            if (valid)
            {
                const int32_t sum = snapshot.data.motors[1].position +
                    snapshot.data.motors[2].position;
                if (std::abs(sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
                    valid = false;
                for (size_t i = 0; i < MOTOR_COUNT && valid; ++i)
                {
                    const MotorFeedback& fb = snapshot.data.motors[i];
                    if (fb.position < 0 || fb.position > 4095 ||
                        std::abs(static_cast<int32_t>(fb.velocity)) > 50)
                        valid = false;
                }
            }
            if (!valid)
            {
                hold_test_status_.store(HoldTestStatus::REJECTED);
                return;
            }
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                hold_command_.motors[i].target_position =
                    snapshot.data.motors[i].position;
                hold_command_.motors[i].target_velocity = 0;
                hold_command_.motors[i].output = 0;
            }
            hold_test_target_snapshot_.Write(hold_command_);
            hold_test_stable_cycles_ = 0;
            ResetPositionSettlement();
            hold_test_status_.store(HoldTestStatus::CAPTURED);
            ESP_LOGI(TAG, "In-place HOLD test captured current pose");
            return;
        }
        if (request == ServoRequest::HOME)
        {
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_HOME_EXECUTION_ENABLE && MOTOR_TORQUE_WRITE_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE
            if (home_scope_requested_.load() == HomeScope::BASE_ONLY ||
                MOTOR_HOME_ALLOW_FULL_EXECUTION)
                ChangeState(MotorInterfaceState::HOMING);
            else
                ESP_LOGE(TAG, "Full Home blocked: shoulder-release gate disabled");
#else
            ESP_LOGW(TAG, "Home execution is disabled at build time");
#endif
            return;
        }
        if (request == ServoRequest::PARK)
        {
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
#if MOTOR_VENDOR_SHOULDER_PARK_ENABLE
            ChangeState(MotorInterfaceState::PARKING);
#else
            ESP_LOGW(TAG, "Park rejected: manufacturer shoulder-release path not validated");
#endif
#else
            ChangeState(MotorInterfaceState::DISARMING);
#endif
            return;
        }
    }
    UpdateCommunicationError();
    ProcessCommunicationFSM();
}

void MotorInterface::LogParkTimeout() const
{
    const int64_t now = esp_timer_get_time();
    ESP_LOGE(TAG, "PARK timeout phase=%u stage=%u comm=%u command_valid=%u; servo torque may remain enabled",
             static_cast<unsigned>(park_phase_), static_cast<unsigned>(park_stage_),
             static_cast<unsigned>(comm_state_), static_cast<unsigned>(park_command_initialized_));
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const auto& fb = park_last_valid_feedback_.motors[i];
        if (!fb.valid)
        {
            ESP_LOGE(TAG, "PARK timeout id=%u final_goal=%d feedback=UNAVAILABLE; errors=NA",
                     static_cast<unsigned>(SERVO_IDS[i]), static_cast<int>(PARK_GOALS[i]));
            continue;
        }
        ESP_LOGE(TAG, "PARK timeout id=%u final_goal=%d commanded_goal=%d command_valid=%u "
                 "last_valid_position=%d velocity=%d feedback_timestamp_us=%lld age_us=%lld "
                 "target_error=%ld tracking_error=%ld",
                 static_cast<unsigned>(SERVO_IDS[i]), static_cast<int>(PARK_GOALS[i]),
                 static_cast<int>(park_command_.motors[i].target_position),
                 static_cast<unsigned>(park_command_initialized_),
                 static_cast<int>(fb.position), static_cast<int>(fb.velocity),
                 static_cast<long long>(fb.timestamp_us), static_cast<long long>(now - fb.timestamp_us),
                 static_cast<long>(PARK_GOALS[i] - fb.position),
                 static_cast<long>(park_command_.motors[i].target_position - fb.position));
    }
}

void MotorInterface::StateParking()
{
    RecordPositionTracking(false, false, false, true);
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_TORQUE_WRITE_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE && MOTOR_VENDOR_SHOULDER_PARK_ENABLE
    if (servo_request_.exchange(ServoRequest::NONE) == ServoRequest::OFF)
        park_stop_pending_ = true;

    if (park_stop_pending_)
    {
        // Do not interrupt a parameter transaction or hand UART to another
        // state while a reply may be in flight.
        output_inhibit_ = true;
        if (park_busy_ || park_goal_busy_)
        {
            const auto result = parameter_fsm_.Poll();
            if (result == ST3215ParameterFSM::Result::FAILED)
            {
                EnterError();
                return;
            }
            if (result != ST3215ParameterFSM::Result::SUCCESS)
                return;
            park_busy_ = false;
            park_goal_busy_ = false;
        }
        if (comm_state_ != MotorCommState::IDLE)
        {
            UpdateCommunicationError();
            ProcessCommunicationFSM();
            return;
        }
        ESP_LOGW(TAG, "Park interrupted: request torque OFF");
        ChangeState(MotorInterfaceState::DISARMING);
        return;
    }
    if (esp_timer_get_time() - park_start_us_ > PARK_TIMEOUT_US)
    {
        tracking_reason_ = tracking::Reason::TIMEOUT;
        LogParkTimeout(); // Before EnterError invalidates current feedback.
        EnterError();
        return;
    }
    if (park_phase_ == ParkPhase::PREPARE)
    {
        // Parameter READs share ServoTask ownership; drain feedback first.
        if (comm_state_ != MotorCommState::IDLE)
        {
            UpdateCommunicationError();
            ProcessCommunicationFSM();
            return;
        }
        if (park_torque_verified_ < 2)
        {
            if (!park_goal_busy_)
            {
                if (parameter_fsm_.VerifyTorqueEnable(12 + park_torque_verified_, true) != ESP_OK)
                { EnterError(); return; }
                park_goal_busy_ = true;
            }
            const auto result = parameter_fsm_.Poll();
            if (result == ST3215ParameterFSM::Result::FAILED)
            { EnterError(); return; }
            if (result == ST3215ParameterFSM::Result::SUCCESS)
            {
                park_goal_busy_ = false;
                ++park_torque_verified_;
            }
            return;
        }
        if (!park_command_initialized_)
        {
            MotorFeedbackFrame preflight{};
            const auto result = CheckEntryFeedback(
                preflight, park_preflight_deadline_us_, "PARK");
            if (result == PreflightResult::WAITING)
            {
                // Keep the serial feedback pump running, without any servo write
                // or ID13 torque change until a fresh complete frame is available.
                UpdateCommunicationError();
                ProcessCommunicationFSM();
                return;
            }
            if (result != PreflightResult::READY)
            {
                ESP_LOGE(TAG, "Park aborted: entry preflight failed");
                EnterError();
                return;
            }
            for (size_t i : {size_t{1}, size_t{2}})
            {
                if (preflight.motors[i].position < 0 || preflight.motors[i].position > 4095 ||
                    std::abs(static_cast<int32_t>(preflight.motors[i].velocity)) > position_settlement::SETTLE_VELOCITY_LIMIT)
                { EnterError(); return; }
            }
            park_last_valid_feedback_ = preflight;
            if (!park_shoulder_path_.Begin(preflight.motors[1].position,
                    preflight.motors[2].position, PARK_GOALS[1], PARK_GOALS[2],
                    HOME_PARK_STEP_COUNTS))
            {
                ESP_LOGE(TAG, "Park aborted: initial shoulder path unsafe (offset/direction/travel)");
                EnterError();
                return;
            }
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
                park_command_.motors[i].target_position =
                    preflight.motors[i].position;
            ESP_LOGI(TAG, "PARK entry ID14 HOLD=%d feedback_timestamp_us=%lld; not a motion inhibit",
                     static_cast<int>(park_command_.motors[3].target_position),
                     static_cast<long long>(preflight.motors[3].timestamp_us));
            park_seed_pending_ = true;
            park_command_initialized_ = true;
        }
        park_phase_ = ParkPhase::MOVE;
        last_comm_cycle_us_ = 0;
        return;
    }
    if (park_phase_ == ParkPhase::MOVE)
    {
        // Stage 4 observes ID15/16/17 together. Stage 2/3 history is required
        // independently of that fresh 200ms window; Reset must not erase history.
        if (position_settled_ && ValidateFeedback(cycle_feedback_, esp_timer_get_time()) &&
            comm_state_ == MotorCommState::IDLE &&
            (park_stage_ != 4 || (park_completed_stages_ & 0x0cu) == 0x0cu))
        {
            park_completed_stages_ |= static_cast<uint8_t>(1u << park_stage_);
            ESP_LOGI(TAG, "PARK stage=%u settled history=0x%02x%s",
                     static_cast<unsigned>(park_stage_), static_cast<unsigned>(park_completed_stages_),
                     park_stage_ == 4 ? " ID15/16/17 jointly stable; ID14 final ramp permitted" : "");
            park_stable_count_ = 0;
            ResetPositionSettlement();
            if (park_stage_ < 5)
            {
                ++park_stage_;
                return;
            }
            ChangeState(MotorInterfaceState::DISARMING);
            return;
        }
        UpdateCommunicationError();
        ProcessCommunicationFSM();
        return;
    }
#else
    EnterError();
#endif
}

bool MotorInterface::IsHomeStageServo(size_t index) const
{
    if (home_phase_ == HomePhase::MOVE_BASE) return index == 0;
    if (home_phase_ == HomePhase::MOVE_SHOULDER) return index == 1;
    if (home_phase_ == HomePhase::MOVE_REST)
    {
        // Elbow, wrist, roll, gripper in conservative one-at-a-time order.
        switch (home_stage_)
        {
            case 0: return index == 3;
            case 1: return index == 4;
            case 2: return index == 5;
            case 3: return index == 6;
            default: return false;
        }
    }
    return false;
}

bool MotorInterface::TryEnterHomeFaultHold(const MotorFeedbackFrame& feedback,
                                          bool operator_abort)
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_HOME_SAFE_FAULT_HOLD_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE
    // No write while parameter FSM or a servo communication cycle owns UART1.
    // ID13 must have historical confirmation of torque ON; never attempt
    // auto-release or auto-enable during an uncertain shoulder phase.
    if (state_ != MotorInterfaceState::HOMING ||
        (comm_state_ != MotorCommState::IDLE &&
         comm_state_ != MotorCommState::PROCESS) ||
        home_busy_ || park_busy_ ||
        home_id13_verified_.load() != HomeId13Verified::ON)
        return false;
    const int64_t now_us = esp_timer_get_time();
    if (!ValidateFeedback(feedback, now_us))
        return false;
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        if (feedback.motors[i].position < 0 ||
            feedback.motors[i].position > 4095)
            return false;
    }
    if (std::abs(static_cast<int32_t>(feedback.motors[1].position) +
                 static_cast<int32_t>(feedback.motors[2].position) - 4094)
        > PARK_SHOULDER_COUPLING_TOLERANCE)
        return false;

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        hold_command_.motors[i].target_position = feedback.motors[i].position;
        hold_command_.motors[i].target_velocity = 0;
        hold_command_.motors[i].output = 0;
    }
    fault_hold_target_snapshot_.Write(hold_command_);
    fault_hold_status_.store(FaultHoldStatus::REQUESTED);
    fault_hold_bench_test_ = false; // No T226 resume after real HOME abort/fault.
    const uint32_t id13 = static_cast<uint32_t>(home_id13_verified_.load());
    const uint32_t phase = static_cast<uint32_t>(home_phase_) + 1u;
    home_fault_diagnostic_.store(
        1u | 2u | (id13 == static_cast<uint32_t>(HomeId13Verified::OFF) ? 4u : 0u) |
        (phase << 8) | (id13 << 16));
    // Operator-requested abort is INTERRUPTED; detected HOME faults FAILED.
    SetOperationSnapshot(MotorOperation::HOME,
        operator_abort ? MotorOperationStatus::INTERRUPTED :
                         MotorOperationStatus::FAILED);
    ChangeState(MotorInterfaceState::FAULT_HOLD);
    ESP_LOGW(TAG, "HOME transitioned to latched FAULT_HOLD; ID13 verified ON");
    return true;
#else
    (void)feedback;
    (void)operator_abort;
    return false;
#endif
}

bool MotorInterface::TryEnterHomeFaultHoldFromSnapshot(bool operator_abort)
{
    // Snapshot is from the last fully completed cycle, not the current
    // PROCESS-stage in-progress frame. The explicit abort path waits for
    // the ongoing UART/feedback cycle to finish before using it.
    if (comm_state_ != MotorCommState::IDLE)
        return false;
    SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
    return GetFeedbackFrame(snapshot) &&
        TryEnterHomeFaultHold(snapshot.data, operator_abort);
}

void MotorInterface::StateHoming()
{
    RecordPositionTracking(false, false, false, true);
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && (MOTOR_HOME_EXECUTION_ENABLE || MOTOR_HOME_COMPILE_CHECK) && MOTOR_TORQUE_WRITE_ENABLE && MOTOR_POSITION_OUTPUT_ENABLE
    // A single ServoTask owns HomePhase and home_stage_. Publish a packed
    // consistent read-only diagnostic snapshot before working this iteration.
    PublishHomeProgress();
    const ServoRequest home_request = servo_request_.exchange(ServoRequest::NONE);
    if (home_request == ServoRequest::OFF)
        home_stop_pending_ = true;
    if (home_request == ServoRequest::HOME_HOLD_ABORT)
        home_abort_hold_pending_ = true;

    if (home_abort_hold_pending_)
    {
        tracking_reason_ = tracking::Reason::OPERATOR_ABORT;
        output_inhibit_ = true;
        // Never interrupt UART parameter transactions. If ID13 is OFF or
        // status/feedback is uncertain, fail closed without asserting hold.
        if (TryEnterHomeFaultHoldFromSnapshot(true))
            return;
        if (home_busy_ || park_busy_ ||
            home_id13_verified_.load() != HomeId13Verified::ON)
        {
            ESP_LOGE(TAG, "HOME hold abort unavailable: ID13 or UART transaction uncertain");
            EnterError();
            return;
        }
        // Communication cycle in progress: wait for it to finish normally.
        // Do not generate a competing UART request.
        if (comm_state_ != MotorCommState::IDLE)
        {
            UpdateCommunicationError();
            ProcessCommunicationFSM();
            return;
        }
        ESP_LOGE(TAG, "HOME hold abort failed: fresh paired feedback unavailable");
        EnterError();
        return;
    }

    if (home_stop_pending_)
    {
        output_inhibit_ = true;
        // Finish any parameter transaction before changing UART ownership.
        if (home_busy_ || park_busy_)
        {
            const auto result = parameter_fsm_.Poll();
            if (result == ST3215ParameterFSM::Result::BUSY) return;
            if (result == ST3215ParameterFSM::Result::FAILED)
            { EnterError(); return; }
            home_busy_ = false;
            park_busy_ = false;
        }
        if (comm_state_ != MotorCommState::IDLE)
        {
            UpdateCommunicationError();
            ProcessCommunicationFSM();
            return;
        }
        ESP_LOGW(TAG, "HOME interrupted by explicit no-park Servo OFF request; ID13 last-verified=%u (not live)",
            static_cast<unsigned>(home_id13_verified_.load()));
        ChangeState(MotorInterfaceState::DISARMING);
        return;
    }

    const int64_t home_now_us = esp_timer_get_time();
    // Watchdog follows the actual stage (including individual MOVE_REST joints).
    // The first iteration after a transition starts a fresh stage budget.
    if (home_watchdog_phase_ != home_phase_ ||
        home_watchdog_stage_ != home_stage_)
    {
        home_watchdog_phase_ = home_phase_;
        home_watchdog_stage_ = home_stage_;
        home_watchdog_start_us_ = home_now_us;
    }

    const bool home_move_stage =
        home_phase_ == HomePhase::MOVE_BASE ||
        home_phase_ == HomePhase::MOVE_SHOULDER ||
        home_phase_ == HomePhase::MOVE_REST;
    const int64_t home_stage_limit_us =
        home_move_stage ? HOME_MOVE_STAGE_TIMEOUT_US :
        (home_phase_ == HomePhase::SETTLE_SHOULDER ?
            HOME_SETTLE_TIMEOUT_US : HOME_PARAMETER_TIMEOUT_US);
    if (home_now_us - home_start_us_ > HOME_MAX_TOTAL_US ||
        home_now_us - home_watchdog_start_us_ > home_stage_limit_us)
    {
        tracking_reason_ = tracking::Reason::TIMEOUT;
        ESP_LOGE(TAG, "HOME timeout phase=%u stage=%u ID13 last-verified=%u (not live); servo torque unknown",
            static_cast<unsigned>(home_phase_),
            static_cast<unsigned>(home_stage_),
            static_cast<unsigned>(home_id13_verified_.load()));
        // Timeout can be a mechanical stall even if UART is healthy.
        // Try the verified torque-ON Current Position Hold only when UART
        // is idle and feedback is fresh; otherwise preserve ERROR semantics.
        if (!TryEnterHomeFaultHoldFromSnapshot())
            EnterError();
        return;
    }

    if (home_phase_ == HomePhase::PREPARE)
    {
        MotorFeedbackFrame preflight{};
        const auto result = CheckEntryFeedback(
            preflight, home_preflight_deadline_us_, "HOME");
        if (result == PreflightResult::WAITING)
        {
            // Only PREPARE may wait for a fresh frame; subsequent HOME
            // phases retain their existing strict fault behavior.
            UpdateCommunicationError();
            ProcessCommunicationFSM();
            return;
        }
        if (result != PreflightResult::READY)
        { EnterError(); return; }
        int32_t shoulder_sum = 0;
        for (size_t i = 0; i < MOTOR_COUNT; ++i)
        {
            const int32_t pos = preflight.motors[i].position;
            const int32_t vel = preflight.motors[i].velocity;
            if (!home_safety::CheckRawJointLimit(i, pos) || std::abs(vel) > 50 ||
                (HOME_GOALS[i] >= 0 &&
                 !home_safety::CheckRawJointLimit(i, HOME_GOALS[i])))
            { EnterError(); return; }
            home_command_.motors[i].target_position = static_cast<int16_t>(pos);
            if (i == 1 || i == 2) shoulder_sum += pos;
        }
        if (std::abs(shoulder_sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
        { EnterError(); return; }
        if (home_scope_active_ == HomeScope::FULL)
        {
            // Initial physical acceptance test is PARK -> FULL HOME only.
            // Reject an arbitrary start pose before any shoulder torque change.
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                const int32_t expected = i == 2 ?
                    HOME_PARK_ID13_RAW : PARK_GOALS[i];
                const int32_t actual = preflight.motors[i].position;
                if (std::abs(actual - expected) > HOME_PARK_START_TOLERANCE)
                {
                    ESP_LOGE(TAG, "FULL HOME blocked: not at PARK id=%u actual=%ld park=%ld",
                             static_cast<unsigned>(motors_[i].GetID()),
                             static_cast<long>(actual), static_cast<long>(expected));
                    EnterError();
                    return;
                }
            }
        }
        home_command_initialized_ = true;
        home_target_snapshot_.Write(home_command_);
        home_phase_ = HomePhase::MOVE_BASE;
        return;
    }

    if (home_phase_ == HomePhase::MOVE_BASE ||
        home_phase_ == HomePhase::MOVE_SHOULDER ||
        home_phase_ == HomePhase::MOVE_REST)
    {
        if (position_settled_ && ValidateFeedback(cycle_feedback_, esp_timer_get_time()) &&
            comm_state_ == MotorCommState::IDLE)
        {
            home_stable_count_ = 0;
            ResetPositionSettlement();
            if (home_phase_ == HomePhase::MOVE_BASE)
            {
                if (home_scope_active_ == HomeScope::BASE_ONLY)
                {
                    SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
                    if (!GetFeedbackFrame(snapshot) ||
                        !ValidateFeedback(snapshot.data, esp_timer_get_time()))
                    { EnterError(); return; }
                    const int32_t shoulder_sum =
                        static_cast<int32_t>(snapshot.data.motors[1].position) +
                        static_cast<int32_t>(snapshot.data.motors[2].position);
                    if (std::abs(shoulder_sum - 4094) >
                        PARK_SHOULDER_COUPLING_TOLERANCE)
                    {
                        if (!TryEnterHomeFaultHoldFromSnapshot())
                            EnterError();
                        return;
                    }
                    for (size_t i = 0; i < MOTOR_COUNT; ++i)
                    {
                        const auto& fb = snapshot.data.motors[i];
                        if (!home_safety::CheckRawJointLimit(i, fb.position) ||
                            std::abs(static_cast<int32_t>(fb.velocity)) > 50)
                        {
                            if (!TryEnterHomeFaultHoldFromSnapshot())
                                EnterError();
                            return;
                        }
                        hold_command_.motors[i].target_position = fb.position;
                    }
                    home_progress_snapshot_.store(11u);
                    ESP_LOGI(TAG, "BASE_ONLY HOME completed without ID13 torque release");
                    ChangeState(MotorInterfaceState::ARMED);
                    return;
                }
                home_phase_ = HomePhase::RELEASE_SHOULDER;
            }
            else if (home_phase_ == HomePhase::MOVE_SHOULDER)
            {
                home_phase_ = HomePhase::SETTLE_SHOULDER;
                home_shoulder_settle_us_ = esp_timer_get_time();
            }
            else if (home_stage_ < 3)
                ++home_stage_;
            else
            {
                // Do not send the pre-Home hold positions when re-entering
                // ARMED. Capture the actual final pose as the new hold.
                SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
                if (!feedback_snapshot_.Read(snapshot) ||
                    !ValidateFeedback(snapshot.data, esp_timer_get_time()))
                { EnterError(); return; }
                const int32_t sum =
                    static_cast<int32_t>(snapshot.data.motors[1].position) +
                    static_cast<int32_t>(snapshot.data.motors[2].position);
                if (std::abs(sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
                { EnterError(); return; }
                // Full HOME cannot declare success based on the passive
                // shoulder coupling sum alone. Confirm every servo is at
                // the operator-selected physical HOME reference.
                for (size_t i = 0; i < MOTOR_COUNT; ++i)
                {
                    const int32_t pos = snapshot.data.motors[i].position;
                    const int32_t vel = snapshot.data.motors[i].velocity;
                    const int32_t allowed_error =
                        i == 2 ? HOME_ID13_REFERENCE_TOLERANCE :
                            position_settlement::POSITION_TOLERANCE;
                    if (!home_safety::CheckRawJointLimit(i, pos) ||
                        std::abs(pos - HOME_REFERENCE_RAW[i]) > allowed_error ||
                        std::abs(vel) > 50)
                    {
                        ESP_LOGE(TAG,
                            "HOME final reference mismatch id=%u pos=%ld ref=%ld vel=%ld",
                            static_cast<unsigned>(motors_[i].GetID()),
                            static_cast<long>(pos),
                            static_cast<long>(HOME_REFERENCE_RAW[i]),
                            static_cast<long>(vel));
                        EnterError();
                        return;
                    }
                    hold_command_.motors[i].target_position =
                        static_cast<int16_t>(pos);
                }
                ESP_LOGI(TAG, "HOME completed; new current pose captured for hold");
                home_progress_snapshot_.store(11u); // COMPLETED, stage 0
                ChangeState(MotorInterfaceState::ARMED);
                session_full_home_.store(home_scope_active_ == HomeScope::FULL &&
                    IsInitializationComplete() &&
                    application_readiness::CalibrationPermitted(IsCalibrationValid()));
            }
            return;
        }
        UpdateCommunicationError();
        ProcessCommunicationFSM();
        return;
    }

    if (home_phase_ == HomePhase::SETTLE_SHOULDER)
    {
        if (esp_timer_get_time() - home_shoulder_settle_us_ >= 1200000 &&
            comm_state_ == MotorCommState::IDLE)
        {
            home_phase_ = HomePhase::SET_SHOULDER_GOAL;
            return;
        }
        UpdateCommunicationError();
        ProcessCommunicationFSM();
        return;
    }

    if (home_phase_ == HomePhase::RELEASE_SHOULDER)
    {
        if (PollParkShoulder(false))
        {
            home_id13_verified_.store(HomeId13Verified::OFF);
            home_phase_ = HomePhase::MOVE_SHOULDER;
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
        }
        return;
    }

    // ID13 is passive while ID12 moves. Synchronize its GOAL to PRESENT
    // before re-enabling Servo ON, without any EEPROM zero-offset write.
    if (home_phase_ == HomePhase::SET_SHOULDER_GOAL)
    {
        if (!home_busy_)
        {
            SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
            if (!feedback_snapshot_.Read(snapshot) ||
                !ValidateFeedback(snapshot.data, esp_timer_get_time()))
            { EnterError(); return; }
            const int32_t id12 = snapshot.data.motors[1].position;
            const int32_t id13 = snapshot.data.motors[2].position;
            if (std::abs(id12 + id13 - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE ||
                std::abs(id12 - HOME_REFERENCE_RAW[1]) > 10 ||
                std::abs(id13 - HOME_REFERENCE_RAW[2]) > HOME_ID13_REFERENCE_TOLERANCE ||
                std::abs(snapshot.data.motors[2].velocity) > 50 ||
                id13 < 0 || id13 > 4095)
            { EnterError(); return; }
            home_shoulder_goal_ = static_cast<uint16_t>(id13);
            home_command_.motors[2].target_position = static_cast<int16_t>(id13);
            if (parameter_fsm_.SetGoalPosition(13, home_shoulder_goal_) != ESP_OK)
            { EnterError(); return; }
            home_busy_ = true;
        }
        const auto result = parameter_fsm_.Poll();
        if (result == ST3215ParameterFSM::Result::FAILED) { EnterError(); return; }
        if (result == ST3215ParameterFSM::Result::SUCCESS)
        {
            home_busy_ = false;
            home_phase_ = HomePhase::VERIFY_SHOULDER_GOAL;
        }
        return;
    }

    if (home_phase_ == HomePhase::VERIFY_SHOULDER_GOAL ||
        home_phase_ == HomePhase::VERIFY_SHOULDER_POSITION)
    {
        if (!home_busy_)
        {
            const esp_err_t err = home_phase_ == HomePhase::VERIFY_SHOULDER_GOAL ?
                parameter_fsm_.VerifyGoalPosition(13, home_shoulder_goal_) :
                parameter_fsm_.VerifyPresentPosition(13, home_shoulder_goal_);
            if (err != ESP_OK) { EnterError(); return; }
            home_busy_ = true;
        }
        const auto result = parameter_fsm_.Poll();
        if (result == ST3215ParameterFSM::Result::FAILED) { EnterError(); return; }
        if (result == ST3215ParameterFSM::Result::SUCCESS)
        {
            home_busy_ = false;
            home_phase_ = home_phase_ == HomePhase::VERIFY_SHOULDER_GOAL ?
                HomePhase::VERIFY_SHOULDER_POSITION : HomePhase::RESTORE_SHOULDER;
        }
        return;
    }

    if (home_phase_ == HomePhase::RESTORE_SHOULDER)
    {
        if (PollParkShoulder(true))
        {
            home_id13_verified_.store(HomeId13Verified::ON);
            home_stage_ = 0;
            home_stable_count_ = 0;
            home_phase_ = HomePhase::MOVE_REST;
            ChangeCommState(MotorCommState::IDLE);
            last_comm_cycle_us_ = 0;
        }
        return;
    }

    EnterError();
#else
    EnterError();
#endif
}

void MotorInterface::StateDisarming()
{
#if MOTOR_TORQUE_WRITE_ENABLE
    if (PollTorque(false, false))
    {
        torque_off_verified_ = true;
        torque_off_public_.store(true);
        if (boot_recheck_mode_after_off_)
        {
            boot_recheck_mode_after_off_ = false;
            ESP_LOGI(TAG, "BOOT_RECOVERY: torque OFF verified; rechecking operating modes");
            ChangeState(MotorInterfaceState::INIT);
            return;
        }
        ChangeState(MotorInterfaceState::DISARMED);
    }
#else
    EnterError();
#endif
}

void MotorInterface::StateFaultHold()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_POSITION_OUTPUT_ENABLE
    const ServoRequest request = servo_request_.exchange(ServoRequest::NONE);
    if (request == ServoRequest::OFF)
    {
        // Explicit release is gravity-sensitive and never automatic.
        ChangeState(MotorInterfaceState::DISARMING);
        return;
    }
    if (request == ServoRequest::FAULT_HOLD_RESUME &&
        fault_hold_bench_test_ &&
        fault_hold_status_.load() == FaultHoldStatus::STABLE)
    {
        fault_hold_bench_test_ = false;
        ChangeState(MotorInterfaceState::ARMED);
        return;
    }
    UpdateCommunicationError();
    ProcessCommunicationFSM();
#else
    EnterError();
#endif
}

void MotorInterface::StateError()
{
    // Output inhibition is NOT a physical torque-off guarantee.
    output_inhibit_ = true;
    if (servo_request_.exchange(ServoRequest::NONE) !=
        ServoRequest::ERROR_RECOVERY)
        return;

    // Parameter transactions may have partially written hardware registers.
    // Do not launch an overlapping read-only scan while one is in flight.
    if (parameter_fsm_.GetResult() == ST3215ParameterFSM::Result::BUSY)
    {
        ESP_LOGE(TAG, "ERROR recovery blocked: parameter transaction busy; reboot required");
        return;
    }

    // No goal, torque or EEPROM writes: let the ordinary INIT double scan
    // decide whether torque is still ON (BOOT_RECOVERY) or fully OFF (READY).
    if (uart_flush_input(uart_num_) != ESP_OK)
    {
        ESP_LOGE(TAG, "ERROR recovery blocked: UART RX flush failed");
        return;
    }
    ResetReceive();
    ChangeCommState(MotorCommState::IDLE);
    current_motor_index_ = 0;
    comm_error_count_ = 0;
    first_error_us_ = 0;
    last_error_us_ = 0;
    boot_recheck_mode_after_off_ = false;
    ESP_LOGW(TAG, "ERROR recovery requested: read-only INIT scan, torque unchanged");
    ChangeState(MotorInterfaceState::INIT);
}

void MotorInterface::ProcessCommunicationFSM()
{
    while (true)
    {
        if (state_ != MotorInterfaceState::DISARMED &&
            state_ != MotorInterfaceState::BOOT_RECOVERY &&
            state_ != MotorInterfaceState::ARMED &&
            state_ != MotorInterfaceState::PARKING &&
            state_ != MotorInterfaceState::HOMING &&
            state_ != MotorInterfaceState::FAULT_HOLD)
            return;

        if (comm_state_ != MotorCommState::IDLE &&
            comm_state_ != MotorCommState::RX_RECOVERY &&
            comm_cycle_start_us_ > 0 &&
            esp_timer_get_time() - comm_cycle_start_us_
                >= COMM_TIMEOUT_US)
        {
#if MOTOR_PERF_LOG_ENABLE
            ++perf_.cycle_timeout_count;
#endif
            CaptureErrorContext("COMM_WATCHDOG", ESP_ERR_TIMEOUT);
            ChangeCommState(MotorCommState::RX_RECOVERY);
            return;
        }

        const MotorCommState previous = comm_state_;

        switch (comm_state_)
        {
            case MotorCommState::IDLE:
                CommIdle();
                break;

            case MotorCommState::SEND_REQUEST:
                CommSendRequest();
                break;

            case MotorCommState::WAIT_RESPONSE:
                CommWaitResponse();
                break;

            case MotorCommState::NEXT_MOTOR:
                CommNextMotor();
                break;

            case MotorCommState::PROCESS:
                CommProcess();
                break;

            case MotorCommState::SYNC_WRITE:
                CommSyncWrite();
                break;

            case MotorCommState::COMPLETE:
                CommComplete();
                return;

            case MotorCommState::RX_RECOVERY:
                CommRxRecovery();
                break;

            default:
                EnterError();
                return;
        }

        if (state_ == MotorInterfaceState::ERROR)
            return;

        // No progress or communication failure -> IDLE.
        if (comm_state_ == previous ||
            comm_state_ == MotorCommState::IDLE)
        {
            return;
        }
    }
}

void MotorInterface::CommIdle()
{
    const int64_t now_us = esp_timer_get_time();

    if (now_us - last_comm_cycle_us_ < COMM_PERIOD_US)
    {
        return;
    }

    last_comm_cycle_us_ = now_us;
    current_motor_index_ = 0;
    cycle_write_sent_ = false;

    comm_cycle_start_us_ = esp_timer_get_time();
    // A new cycle must not inherit valid flags
    // from the previous cycle.
    cycle_feedback_ = {};

    ChangeCommState(MotorCommState::SEND_REQUEST);
}


void MotorInterface::CommSendRequest()
{
    if (current_motor_index_ >= MOTOR_COUNT)
    {
        ChangeCommState(MotorCommState::COMPLETE);
        return;
    }

    ST3215Request request{};

    request.command = ST3215Command::READ;
    request.id = motors_[current_motor_index_].GetID();
    request.address = FEEDBACK_ADDRESS;
    request.data_size = FEEDBACK_SIZE;

    uint8_t tx_buffer[ST3215::MAX_PACKET_SIZE]{};
    size_t tx_len = 0;

    esp_err_t ret = ST3215::Serialize(
        request,
        tx_buffer,
        sizeof(tx_buffer),
        tx_len
    );

    if (ret != ESP_OK)
    {
        CaptureErrorContext("FEEDBACK_REQUEST_FAILED", ret);
        HandleCommunicationFailure();
        return;
    }

    ret = uart_flush_input(uart_num_);

    if (ret != ESP_OK)
    {
        CaptureErrorContext("FEEDBACK_REQUEST_FAILED", ret);
        HandleCommunicationFailure();
        return;
    }

    ret = SendRequest(
        tx_buffer,
        tx_len,
        pdMS_TO_TICKS(2)
    );

    if (ret != ESP_OK)
    {
        // TX may still be active after a timeout.
        // Do not start another request blindly.
        CaptureErrorContext("FEEDBACK_TX_FAILED", ret);
        EnterError();
        return;
    }

    BeginReceive(request.id, request.data_size);

    ChangeCommState(MotorCommState::WAIT_RESPONSE);
}


void MotorInterface::CommWaitResponse()
{
    ST3215Response response{};
    int64_t completed_us = 0;

    const ServoReceiveStatus result =
        ReceiveResponse(response, completed_us);

    if (result == ServoReceiveStatus::WAITING)
        return;

    if (result != ServoReceiveStatus::COMPLETE)
    {
        CaptureErrorContext("FEEDBACK_RESPONSE_INVALID_OR_TIMEOUT");
        ChangeCommState(MotorCommState::RX_RECOVERY);
        return;
    }

    MotorFeedback feedback{};

    const esp_err_t ret = ST3215::DecodeFeedback(
        response,
        completed_us,
        feedback
    );

    if (ret != ESP_OK)
    {
        CaptureErrorContext("FEEDBACK_DECODE_FAILED", ret);
        ChangeCommState(MotorCommState::RX_RECOVERY);
        return;
    }

    motors_[current_motor_index_].SetFeedback(feedback);

    cycle_feedback_.motors[current_motor_index_] =
        feedback;

    ChangeCommState(MotorCommState::NEXT_MOTOR);
}

void MotorInterface::CommNextMotor()
{
    ++current_motor_index_;

    if (current_motor_index_ < MOTOR_COUNT)
    {
        ChangeCommState(MotorCommState::SEND_REQUEST);
    }
    else
    {
        ChangeCommState(MotorCommState::PROCESS);
    }
}

void MotorInterface::CommProcess()
{
    const int64_t now_us = esp_timer_get_time();

    // 1. Feedback validation
    if (!ValidateFeedback(cycle_feedback_, now_us))
    {
        HandleCommunicationFailure();
        return;
    }

    // Entry feedback acquisition must never emit goals before torque/alignment checks.
    if (state_ == MotorInterfaceState::PARKING && park_phase_ != ParkPhase::MOVE)
    {
        output_inhibit_ = true;
        command_valid_ = false;
        ChangeCommState(MotorCommState::COMPLETE);
        return;
    }

    // Operator HOME-hold abort: do not send another moving HOME target.
    // CommComplete will publish the complete feedback and StateHoming will
    // capture a hold goal at the next idle ServoTask iteration.
    if (state_ == MotorInterfaceState::HOMING && home_abort_hold_pending_)
    {
        output_inhibit_ = true;
        command_valid_ = false;
        ChangeCommState(MotorCommState::COMPLETE);
        return;
    }

    // DISARMED publishes feedback only; never runs PID or transmits commands.
    if (state_ != MotorInterfaceState::ARMED &&
        state_ != MotorInterfaceState::PARKING &&
        state_ != MotorInterfaceState::HOMING &&
        state_ != MotorInterfaceState::FAULT_HOLD)
    {
        ChangeControlValidity(false);
        command_valid_ = false;
        cycle_command_ = {};
        output_inhibit_ = true;
        ChangeCommState(MotorCommState::COMPLETE);
        return;
    }

#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    // Initial hold, park, and home targets are owned by the Servo FSM, not JSON.
    if (state_ == MotorInterfaceState::PARKING || state_ == MotorInterfaceState::HOMING)
    {
        // Integrate goal from previous commanded position rather than from
        // feedback. Otherwise a 3-count command can stall indefinitely.
        if (state_ == MotorInterfaceState::HOMING)
        {
            if (!home_command_initialized_) { EnterError(); return; }
            // ID13 is passive while ID12 moves. Monitor the physical pairing,
            // not only commanded tracking, to catch a drifting shoulder.
            if (home_phase_ == HomePhase::MOVE_SHOULDER ||
                home_phase_ == HomePhase::SETTLE_SHOULDER)
            {
                const int32_t shoulder_sum =
                    static_cast<int32_t>(cycle_feedback_.motors[1].position) +
                    static_cast<int32_t>(cycle_feedback_.motors[2].position);
                if (std::abs(shoulder_sum - 4094) >
                    PARK_SHOULDER_COUPLING_TOLERANCE)
                {
                    ESP_LOGE(TAG, "HOME shoulder coupling diverged id12=%d id13=%d",
                        static_cast<int>(cycle_feedback_.motors[1].position),
                        static_cast<int>(cycle_feedback_.motors[2].position));
                    if (!TryEnterHomeFaultHold(cycle_feedback_))
                        EnterError();
                    return;
                }
            }
            if (home_scope_active_ == HomeScope::FULL &&
                (home_phase_ == HomePhase::MOVE_SHOULDER ||
                 home_phase_ == HomePhase::SETTLE_SHOULDER))
            {
                const int32_t id12 = cycle_feedback_.motors[1].position;
                const int32_t id13 = cycle_feedback_.motors[2].position;
                const int32_t margin = HOME_SHOULDER_CORRIDOR_MARGIN;
                const bool within =
                    id12 >= PARK_GOALS[1] - margin &&
                    id12 <= HOME_REFERENCE_RAW[1] + margin &&
                    id13 >= HOME_REFERENCE_RAW[2] - margin &&
                    id13 <= HOME_PARK_ID13_RAW + margin;
                if (!within)
                {
                    ESP_LOGE(TAG,
                             "HOME shoulder raw corridor exceeded id12=%ld id13=%ld",
                             static_cast<long>(id12), static_cast<long>(id13));
                    // ID13 may be torque OFF here: never assume an active
                    // torque-hold is safe. ERROR inhibits further commands.
                    EnterError();
                    return;
                }
            }
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                if (HOME_GOALS[i] < 0) continue;
                const int32_t error = static_cast<int32_t>(home_command_.motors[i].target_position) -
                    static_cast<int32_t>(cycle_feedback_.motors[i].position);
                if (!home_safety::CheckRawJointLimit(i, cycle_feedback_.motors[i].position) ||
                    !home_safety::CheckRawJointLimit(i, home_command_.motors[i].target_position) ||
                    std::abs(error) > PARK_MAX_TRACKING_ERROR)
                {
                    tracking_reason_ = tracking::Reason::TRACKING_OR_LIMIT;
                    if (!TryEnterHomeFaultHold(cycle_feedback_))
                        EnterError();
                    return;
                }
            }
            const bool moving = home_phase_ == HomePhase::MOVE_BASE ||
                home_phase_ == HomePhase::MOVE_SHOULDER ||
                home_phase_ == HomePhase::MOVE_REST;
            if (moving && now_us - home_last_goal_us_ >= PARK_GOAL_PERIOD_US)
            {
                home_last_goal_us_ = now_us;
                for (size_t i = 0; i < MOTOR_COUNT; ++i)
                {
                    if (HOME_GOALS[i] < 0 || !IsHomeStageServo(i)) continue;
                    const int32_t last = home_command_.motors[i].target_position;
                    const int32_t step = std::clamp(
                        static_cast<int32_t>(HOME_GOALS[i]) - last,
                        -HOME_PARK_STEP_COUNTS, HOME_PARK_STEP_COUNTS);
                    const int32_t next = last + step;
                    if (!home_safety::CheckRawJointLimit(i, next))
                    {
                        if (!TryEnterHomeFaultHold(cycle_feedback_))
                            EnterError();
                        return;
                    }
                    home_command_.motors[i].target_position = static_cast<int16_t>(next);
                }
            }
            cycle_command_ = home_command_;
            home_target_snapshot_.Write(home_command_);
            command_valid_ = true;
            ChangeControlValidity(true);
            output_inhibit_ = false;
            ChangeCommState(MotorCommState::SYNC_WRITE);
            return;
        }
        if (!park_command_initialized_)
        {
            EnterError();
            return;
        }
        const int32_t shoulder_sum =
            static_cast<int32_t>(cycle_feedback_.motors[1].position) +
            static_cast<int32_t>(cycle_feedback_.motors[2].position);
        if (std::abs(shoulder_sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)
        {
            ESP_LOGE(TAG, "Park aborted: dual shoulder coupling mismatch");
            EnterError();
            return;
        }
        static int64_t last_shoulder_log_us = 0;
        if (now_us - last_shoulder_log_us >= 250000)
        {
            last_shoulder_log_us = now_us;
            ESP_LOGI(TAG,
                "PARK shoulder dual: id12=%d id13=%d sum_error=%ld stage=%u "
                "ID14 goal=%d actual=%d hold_error=%ld pre_stage_displacement=%u",
                static_cast<int>(cycle_feedback_.motors[1].position),
                static_cast<int>(cycle_feedback_.motors[2].position),
                static_cast<long>(shoulder_sum - 4094),
                static_cast<unsigned>(park_stage_),
                static_cast<int>(park_command_.motors[3].target_position),
                static_cast<int>(cycle_feedback_.motors[3].position),
                static_cast<long>(park_command_.motors[3].target_position - cycle_feedback_.motors[3].position),
                static_cast<unsigned>(!IsParkStageServo(3) &&
                    std::abs(park_command_.motors[3].target_position - cycle_feedback_.motors[3].position) >
                        position_settlement::SETTLE_POSITION_DELTA));
        }
        for (size_t i = 0; i < MOTOR_COUNT; ++i)
        {
            if (PARK_GOALS[i] < 0) continue;
            const int32_t tracking_error =
                static_cast<int32_t>(park_command_.motors[i].target_position) -
                static_cast<int32_t>(cycle_feedback_.motors[i].position);
            if (cycle_feedback_.motors[i].position < 0 || cycle_feedback_.motors[i].position > 4095 ||
                std::abs(tracking_error) > PARK_MAX_TRACKING_ERROR ||
                (park_seed_pending_ && (i == 1 || i == 2) &&
                 std::abs(tracking_error) > HOME_PARK_STEP_COUNTS))
            {
                ESP_LOGE(TAG, "Park aborted: servo id=%u tracking error=%ld",
                         static_cast<unsigned>(motors_[i].GetID()),
                         static_cast<long>(tracking_error));
                EnterError();
                return;
            }
        }
        if (park_seed_pending_)
        {
            // Re-capture latest complete cycle: first packet holds BOTH actual
            // positions. Revalidate the path rather than snap to symmetry.
            for (size_t i : {size_t{1}, size_t{2}})
            {
                if (std::abs(static_cast<int32_t>(cycle_feedback_.motors[i].velocity)) >
                    position_settlement::SETTLE_VELOCITY_LIMIT)
                { EnterError(); return; }
            }
            if (!park_shoulder_path_.Begin(cycle_feedback_.motors[1].position,
                    cycle_feedback_.motors[2].position, PARK_GOALS[1], PARK_GOALS[2],
                    HOME_PARK_STEP_COUNTS))
            { EnterError(); return; }
            for (size_t i : {size_t{1}, size_t{2}})
                park_command_.motors[i].target_position = cycle_feedback_.motors[i].position;
            park_seed_pending_ = false;
            park_last_goal_us_ = now_us;
        }
        if (!UpdateParkStallCompensation(now_us)) return;
        if (now_us - park_last_goal_us_ >= PARK_GOAL_PERIOD_US)
        {
            park_last_goal_us_ = now_us;
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                if (i == 1 || i == 2 || PARK_GOALS[i] < 0 || !IsParkStageServo(i)) continue; // common shoulder path below
                const int32_t last = park_command_.motors[i].target_position;
                const int32_t step = std::clamp(
                    static_cast<int32_t>(park_stage_ == 1 && i == 3 ? park_stall_.Goal(ParkStageGoal(i)) : ParkStageGoal(i)) - last,
                    -HOME_PARK_STEP_COUNTS, HOME_PARK_STEP_COUNTS);
                park_command_.motors[i].target_position =
                    static_cast<int16_t>(last + step);
            }
            if (park_stage_ == 0)
            {
                park_shoulder_path_.Advance();
                park_command_.motors[1].target_position = park_shoulder_path_.A();
                park_command_.motors[2].target_position = park_shoulder_path_.B();
            }
        }
        cycle_command_ = park_command_;
    }
    else
    {
        // The bench fault latch must never chase a drifting joint.
        // Abort new writes on excessive tracking deviation; physical
        // torque remains uncertain in ERROR and must be supervised.
        if (state_ == MotorInterfaceState::FAULT_HOLD)
        {
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                const int32_t actual = cycle_feedback_.motors[i].position;
                const int32_t goal = hold_command_.motors[i].target_position;
                if (actual < 0 || actual > 4095 ||
                    std::abs(actual - goal) > PARK_MAX_TRACKING_ERROR)
                {
                    ESP_LOGE(TAG, "FAULT_HOLD tracking fault id=%u actual=%ld goal=%ld",
                        static_cast<unsigned>(motors_[i].GetID()),
                        static_cast<long>(actual),
                        static_cast<long>(goal));
                    EnterError();
                    return;
                }
            }
        }
        if (state_ == MotorInterfaceState::ARMED && !ProcessPositionMove(now_us)) return;
        cycle_command_ = hold_command_;
    }
    command_valid_ = true;
    ChangeControlValidity(true);
    output_inhibit_ = false;
    ChangeCommState(MotorCommState::SYNC_WRITE);
    return;
#endif
    // 2. Command validation
    SharedSnapshotFrame<MotorCommandFrame> cmd_frame{};

    command_valid_ =
        command_snapshot_.Read(cmd_frame) &&
        ValidateCommand(cmd_frame, now_us);

    if (!command_valid_)
    {
        ChangeControlValidity(false);
        cycle_command_ = {};
        output_inhibit_ = true;

        ChangeCommState(MotorCommState::SYNC_WRITE);
        return;
    }

    cycle_command_ = cmd_frame.data;
    ChangeControlValidity(true);

#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    // The servo owns the low-level position loop. Never call the ESP32 PID.
    // Physical transmission remains behind MOTOR_POSITION_OUTPUT_ENABLE and ARM.
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const int32_t target = cycle_command_.motors[i].target_position;
        if (target < 0 || target > 4095)
        {
            ChangeControlValidity(false);
            output_inhibit_ = true;
            ChangeCommState(MotorCommState::COMPLETE);
            return;
        }
    }
    output_inhibit_ = false;
    ChangeCommState(MotorCommState::SYNC_WRITE);
    return;
#else
    // 3. PID update timing
    if (last_pid_update_us_ == 0)
    {
        last_pid_update_us_ = now_us;
        output_inhibit_ = true;

        ChangeCommState(MotorCommState::SYNC_WRITE);
        return;
    }

    const float dt =
        static_cast<float>(now_us - last_pid_update_us_)
        * 1.0e-6f;

    if (!std::isfinite(dt) ||
        dt <= 0.0f ||
        dt > 0.03f)
    {
        ChangeControlValidity(false);
        output_inhibit_ = true;

        ChangeCommState(MotorCommState::SYNC_WRITE);
        return;
    }

    // 4. PID calculation: never allow non-finite values into integer PWM.
    if (!ProcessPID(dt))
    {
        ChangeControlValidity(false);
        cycle_command_ = {};
        output_inhibit_ = true;
        ChangeCommState(MotorCommState::SYNC_WRITE);
        return;
    }

    last_pid_update_us_ = now_us;

    output_inhibit_ = false;

    ChangeCommState(MotorCommState::SYNC_WRITE);
#endif  // MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
}

esp_err_t MotorInterface::SendSyncPWM(
    const MotorCommandFrame& command)
{
    uint8_t ids[MOTOR_COUNT]{};
    uint8_t pwm_data[MOTOR_COUNT * PWM_OUTPUT_SIZE]{};

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        ids[i] = motors_[i].GetID();

        const int16_t limited_output = std::clamp(
            command.motors[i].output,
            PWM_MIN,
            PWM_MAX
        );

        const esp_err_t ret = ST3215::EncodePWM(
            limited_output,
            &pwm_data[i * PWM_OUTPUT_SIZE]);

        if (ret != ESP_OK)
            return ret;
    }

    ST3215Request request{};

    request.command = ST3215Command::SYNC_WRITE;
    request.address = PWM_OUTPUT_ADDRESS;
    request.data_size = PWM_OUTPUT_SIZE;
    request.servo_ids = ids;
    request.servo_count = MOTOR_COUNT;
    request.data = pwm_data;
    request.data_len = sizeof(pwm_data);

    uint8_t tx_buffer[ST3215::MAX_PACKET_SIZE]{};
    size_t tx_len = 0;

    const esp_err_t ret = ST3215::Serialize(
        request,
        tx_buffer,
        sizeof(tx_buffer),
        tx_len);

    if (ret != ESP_OK)
        return ret;

    return SendRequest(
        tx_buffer,
        tx_len,
        pdMS_TO_TICKS(2));
}


esp_err_t MotorInterface::SendSyncPosition(
    const MotorCommandFrame& command)
{
    constexpr uint8_t POSITION_ADDRESS = 42;
    constexpr uint8_t POSITION_SIZE = 2;

    uint8_t ids[MOTOR_COUNT]{};
    uint8_t position_data[MOTOR_COUNT * POSITION_SIZE]{};

    size_t servo_count = 0;
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        // Only HOME retains the passive ID13 alignment procedure.
        if ((state_ == MotorInterfaceState::HOMING &&
            (home_phase_ == HomePhase::MOVE_SHOULDER ||
             home_phase_ == HomePhase::SETTLE_SHOULDER)) &&
            motors_[i].GetID() == 13)
            continue;

        const int32_t target = command.motors[i].target_position;
        if (target < 0 || target > 4095)
            return ESP_ERR_INVALID_ARG;

        ids[servo_count] = motors_[i].GetID();
        const uint16_t raw = static_cast<uint16_t>(target);
        position_data[servo_count * POSITION_SIZE] =
            static_cast<uint8_t>(raw & 0xFF);
        position_data[servo_count * POSITION_SIZE + 1] =
            static_cast<uint8_t>((raw >> 8) & 0xFF);
        ++servo_count;
    }

    if (servo_count == 0)
        return ESP_ERR_INVALID_STATE;

    ST3215Request request{};

    request.command = ST3215Command::SYNC_WRITE;
    request.address = POSITION_ADDRESS;
    request.data_size = POSITION_SIZE;
    request.servo_ids = ids;
    request.servo_count = servo_count;
    request.data = position_data;
    request.data_len = servo_count * POSITION_SIZE;

    uint8_t tx_buffer[ST3215::MAX_PACKET_SIZE]{};
    size_t tx_len = 0;

    const esp_err_t err = ST3215::Serialize(
        request,
        tx_buffer,
        sizeof(tx_buffer),
        tx_len
    );

    if (err != ESP_OK)
        return err;

    const esp_err_t sent = SendRequest(tx_buffer, tx_len, pdMS_TO_TICKS(2));
    const int64_t tx_time = esp_timer_get_time();
    if (state_ == MotorInterfaceState::PARKING && sent == ESP_OK && !park_first_tx_logged_)
    {
        park_first_tx_logged_ = true;
        ESP_LOGI(TAG, "PARK first TX ID14 goal=%d timestamp_us=%lld; UART completion, not register readback",
                 static_cast<int>(command.motors[3].target_position), static_cast<long long>(tx_time));
    }
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    if (state_ == MotorInterfaceState::PARKING && park_stage_ == 1)
        park_stall_.Transmitted(command.motors[3].target_position, sent == ESP_OK, tx_time);
#endif
    for (size_t j = 0; j < servo_count; ++j)
    {
        const size_t i = ids[j] - 11;
        position_settlement_.Transmitted(i, command.motors[i].target_position,
                                         sent == ESP_OK, tx_time);
    }
    if (state_ == MotorInterfaceState::HOMING || state_ == MotorInterfaceState::PARKING)
    {
        for (size_t j = 0; j < servo_count; ++j)
        {
            if (ids[j] != tracking::Recorder::SERVO_ID) continue;
            portENTER_CRITICAL(&tracking_mux_);
            tracking_.Tx(command.motors[tracking::Recorder::SERVO_ID - 11].target_position,
                         sent == ESP_OK, tx_time);
            portEXIT_CRITICAL(&tracking_mux_);
            break;
        }
    }
    return sent;
}


void MotorInterface::CommSyncWrite()
{
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    constexpr bool output_enabled =
        MOTOR_POSITION_OUTPUT_ENABLE;
#else
    constexpr bool output_enabled =
        MOTOR_PWM_OUTPUT_ENABLE;
#endif

    if ((state_ == MotorInterfaceState::ARMED &&
         (move_status_.load()==position_move::Status::STOP_REQUESTED ||
          move_status_.load()==position_move::Status::UNKNOWN)) ||
        !output_enabled ||
        (state_ != MotorInterfaceState::ARMED &&
         state_ != MotorInterfaceState::PARKING &&
         state_ != MotorInterfaceState::HOMING &&
         state_ != MotorInterfaceState::FAULT_HOLD) ||
        (servo_request_.load() == ServoRequest::OFF || park_stop_pending_ ||
         home_stop_pending_) ||
        !command_valid_ ||
        output_inhibit_)
    {
        ChangeCommState(MotorCommState::COMPLETE);
        return;
    }

    if (esp_timer_get_time() - comm_cycle_start_us_
        >= CYCLE_BUDGET_US)
    {
#if MOTOR_PERF_LOG_ENABLE
        ++perf_.cycle_timeout_count;
#endif
        HandleCommunicationFailure();
        return;
    }

    esp_err_t err = ESP_FAIL;

#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    err = SendSyncPosition(cycle_command_);
#else
    err = SendSyncPWM(cycle_command_);
#endif

    if (err != ESP_OK)
    {
        tracking_reason_ = tracking::Reason::TX_FAILED;
        EnterError();
        return;
    }

    cycle_write_sent_ = true;
    ChangeCommState(MotorCommState::COMPLETE);
}

bool MotorInterface::EvaluatePositionSettlement(const MotorCommandFrame& goals, uint8_t mask)
{
    std::array<position_settlement::Sample, MOTOR_COUNT> samples{};
    const int64_t now = esp_timer_get_time();
    const bool valid = cycle_write_sent_ && ValidateFeedback(cycle_feedback_, now);
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const auto& fb = cycle_feedback_.motors[i];
        samples[i] = {goals.motors[i].target_position,
                      cycle_command_.motors[i].target_position,
                      fb.position, fb.velocity, fb.timestamp_us, valid && fb.valid};
    }
    return position_settlement_.Observe(samples, mask, now, FEEDBACK_TIMEOUT_US);
}

void MotorInterface::CommComplete()
{
#if MOTOR_PERF_LOG_ENABLE
    const int64_t elapsed_us =
        esp_timer_get_time() - comm_cycle_start_us_;

    ++perf_.cycle_count;
    perf_.cycle_total_us += elapsed_us;
    if (elapsed_us > perf_.cycle_max_us)
    {
        perf_.cycle_max_us = elapsed_us;
    }
#endif

    // Readiness consumes a small atomic diagnostic, never the UART/snapshot reader.
    const int64_t ready_now=esp_timer_get_time();
    bool ready_feedback=ValidateFeedback(cycle_feedback_,ready_now);
    position_move::Goals ready_raw{};int64_t oldest=ready_now;
    for(size_t i=0;i<MOTOR_COUNT;++i) {
        ready_raw[i]=cycle_feedback_.motors[i].position;
        oldest=std::min(oldest,cycle_feedback_.motors[i].timestamp_us);
    }
    ready_feedback=ready_feedback && position_move::ValidGoals(ready_raw) &&
        std::abs(int(ready_raw[1])+ready_raw[2]-4094)<=position_move::FEEDBACK_COUPLING_LIMIT;
    application_feedback_ms_.store(ready_feedback?static_cast<uint32_t>(oldest/1000)+1:0);
    if (state_ == MotorInterfaceState::PARKING &&
        ValidateFeedback(cycle_feedback_, esp_timer_get_time()))
        park_last_valid_feedback_ = cycle_feedback_;
    // All seven feedback responses were validated.
    feedback_snapshot_.Write(cycle_feedback_);
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    if (state_ == MotorInterfaceState::FAULT_HOLD)
    {
        bool stable = cycle_write_sent_;
        if (stable)
        {
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                const int32_t diff =
                    static_cast<int32_t>(hold_command_.motors[i].target_position) -
                    static_cast<int32_t>(cycle_feedback_.motors[i].position);
                const int32_t velocity = cycle_feedback_.motors[i].velocity;
                if (std::abs(diff) > 10 || std::abs(velocity) > 50)
                { stable = false; break; }
            }
        }
        fault_hold_stable_cycles_ = stable ?
            static_cast<uint8_t>(std::min<int>(fault_hold_stable_cycles_ + 1, 10)) : 0;
        fault_hold_status_.store(fault_hold_stable_cycles_ >= 10 ?
            FaultHoldStatus::STABLE : FaultHoldStatus::WRITE_SENT);
    }
    if (state_ == MotorInterfaceState::ARMED && !move_active_)
    {
        const HoldTestStatus status = hold_test_status_.load();
        if ((status == HoldTestStatus::CAPTURED ||
             status == HoldTestStatus::WRITE_SENT ||
             status == HoldTestStatus::FEEDBACK_STABLE))
        {
            position_settled_ = EvaluatePositionSettlement(hold_command_, 0x7f);
            hold_test_stable_cycles_ = position_settlement_.Count();
            hold_test_status_.store(position_settled_ ?
                HoldTestStatus::FEEDBACK_STABLE : HoldTestStatus::WRITE_SENT);
        }
    }

    if (state_ == MotorInterfaceState::HOMING && home_command_initialized_)
    {
        const bool moving = home_phase_ == HomePhase::MOVE_BASE ||
            home_phase_ == HomePhase::MOVE_SHOULDER ||
            home_phase_ == HomePhase::MOVE_REST;
        if (moving)
        {
            MotorCommandFrame goals{};
            uint8_t mask = 0;
            for (size_t i = 0; i < MOTOR_COUNT; ++i)
            {
                if (HOME_GOALS[i] < 0 || !IsHomeStageServo(i)) continue;
                goals.motors[i].target_position = HOME_GOALS[i];
                mask |= 1u << i;
            }
            position_settled_ = EvaluatePositionSettlement(goals, mask);
            home_stable_count_ = position_settlement_.Count();
        }
    }
    if (state_ == MotorInterfaceState::ARMED && move_active_) {
        auto expected=move_status_.load();
        const bool stopping=expected==position_move::Status::SETTLING;
        MotorCommandFrame goals=move_stop_goal_;
        if (!stopping) for(size_t i=0;i<MOTOR_COUNT;++i)
            goals.motors[i].target_position=move_trajectory_.Goal()[i];
        if ((stopping || expected==position_move::Status::RUNNING) &&
            EvaluatePositionSettlement(goals, 0x7f) &&
            move_status_.compare_exchange_strong(expected, stopping ?
                position_move::Status::STOPPED_HOLD : position_move::Status::SETTLED)) {
            move_active_=false;
            move_finished_=!stopping;
        }
    }
    if (state_ == MotorInterfaceState::PARKING &&
        park_phase_ == ParkPhase::MOVE)
    {
        MotorCommandFrame goals{};
        uint8_t mask = 0;
        for (size_t i = 0; i < MOTOR_COUNT; ++i)
        {
            // Stage 4 is also the final pre-elbow gate. Reuse the SAME Observer
            // window for all three distal joints, not old per-stage settled flags.
            if (PARK_GOALS[i] < 0 ||
                !(IsParkStageServo(i) || (park_stage_ == 4 && (i == 4 || i == 5)))) continue;
            goals.motors[i].target_position = ParkStageGoal(i);
            mask |= 1u << i;
        }
        position_settled_ = EvaluatePositionSettlement(goals, mask);
        park_stable_count_ = position_settlement_.Count();
    }
#endif

#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION && MOTOR_POSITION_FB_LOG_ENABLE
    static int64_t last_log_us = 0;
    const int64_t now_us = esp_timer_get_time();

    if (now_us - last_log_us >= 1000000)
    {
        last_log_us = now_us;

        for (size_t i = 0; i < MOTOR_COUNT; ++i)
        {
            const auto& fb = cycle_feedback_.motors[i];

            ESP_LOGI(
                TAG,
                "POSITION FB id=%u pos=%d vel=%d current=%d valid=%u",
                static_cast<unsigned>(motors_[i].GetID()),
                static_cast<int>(fb.position),
                static_cast<int>(fb.velocity),
                static_cast<int>(fb.current),
                static_cast<unsigned>(fb.valid)
            );
        }
    }
#endif

    RecordPositionTracking();
    ChangeCommState(MotorCommState::IDLE);
}


void MotorInterface::RecordCommunicationError()
{
    const int64_t now_us = esp_timer_get_time();

    if (comm_error_count_ == 0 ||
        now_us - first_error_us_ >= ERROR_WINDOW_US)
    {
        comm_error_count_ = 1;
        first_error_us_ = now_us;
    }
    else
    {
        ++comm_error_count_;
    }

    last_error_us_ = now_us;

    if (comm_error_count_ >= ERROR_THRESHOLD)
    {
        EnterError();
    }
}

void MotorInterface::UpdateCommunicationError()
{
    if (comm_error_count_ == 0)
        return;

    const int64_t now_us = esp_timer_get_time();

    if (now_us - last_error_us_ >= ERROR_WINDOW_US)
    {
        comm_error_count_ = 0;
        first_error_us_ = 0;
        last_error_us_ = 0;
    }
}


void MotorInterface::HandleCommunicationFailure()
{
    session_full_home_.store(false);
    application_feedback_ms_.store(0);
    AbortPositionMove("COMM_ERROR");
    if (state_ == MotorInterfaceState::ERROR)
        return;

    if (!pending_error_.valid) CaptureErrorContext("FEEDBACK_OR_COMM_FAILURE");
    ChangeControlValidity(false);
#if MOTOR_PERF_LOG_ENABLE
    ++perf_.error_count;
#endif

    // Stop normal output updates immediately.
    output_inhibit_ = true;

    // Abort the current communication cycle.
    ResetReceive();

    ChangeCommState(MotorCommState::IDLE);
    current_motor_index_ = 0;

    // Invalidate all feedback in this cycle.
    cycle_feedback_ = {};

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        motors_[i].SetFeedback(MotorFeedback{});
    }

    // Publish invalid feedback.
    feedback_snapshot_.Write(cycle_feedback_);

    // Count this failure once.
    RecordCommunicationError();
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION
    if (state_ == MotorInterfaceState::PARKING && park_stage_ == 1 && park_stall_.Active())
        EnterError(); // Compensation cannot continue across a communication failure.
#endif
    pending_error_.valid=false;
}

void MotorInterface::CaptureErrorContext(const char* reason, esp_err_t uart_error)
{
    ErrorDiagnostic d{}; d.valid=true; d.reason=reason;
    d.timestamp_us=esp_timer_get_time(); d.motor_state=static_cast<int>(state_);
    d.comm_state=static_cast<int>(comm_state_); d.uart_error=uart_error;
    d.parameter_result=static_cast<int>(parameter_fsm_.GetResult());
    d.operation=static_cast<int>(GetOperationSnapshot().operation);
    d.communication_errors=comm_error_count_;
    size_t feedback_index=current_motor_index_;
    if (state_==MotorInterfaceState::INIT || state_==MotorInterfaceState::READY ||
        state_==MotorInterfaceState::ARMING || state_==MotorInterfaceState::DISARMING) {
        // Parameter transactions use their own servo index, not the feedback cursor.
        const auto id=parameter_fsm_.GetServoID();
        feedback_index=(id>=11 && id<=17) ? static_cast<size_t>(id-11) : MOTOR_COUNT;
    }
    if (feedback_index < MOTOR_COUNT) {
        d.servo_id=motors_[feedback_index].GetID();
        const auto& fb=cycle_feedback_.motors[feedback_index];
        if(fb.valid && fb.timestamp_us>0) d.feedback_age_us=d.timestamp_us-fb.timestamp_us;
    }
    pending_error_=d;
}

void MotorInterface::EnterError()
{
    AbortPositionMove(std::strcmp(move_reason_.load(), "NONE") == 0 ? "SERVO_ERROR" : move_reason_.load());
    if (state_ == MotorInterfaceState::ERROR)
        return;

    if (!pending_error_.valid) CaptureErrorContext("FSM_ERROR");
    pending_error_.communication_errors=comm_error_count_;
    error_diagnostic_.Write(pending_error_);
    pending_error_.valid=false;
    ESP_LOGE(
        TAG,
        "ENTER ERROR: motor_state=%u init_state=%u "
        "servo_index=%u param_result=%u param_error=%s",
        static_cast<unsigned>(state_),
        static_cast<unsigned>(init_state_),
        static_cast<unsigned>(init_motor_index_),
        static_cast<unsigned>(parameter_fsm_.GetResult()),
        esp_err_to_name(parameter_fsm_.GetError())
    );
        
    if (state_ == MotorInterfaceState::FAULT_HOLD)
        fault_hold_status_.store(FaultHoldStatus::FAILED);
    if (hold_test_status_.load() == HoldTestStatus::PENDING ||
        hold_test_status_.load() == HoldTestStatus::CAPTURED ||
        hold_test_status_.load() == HoldTestStatus::WRITE_SENT)
        hold_test_status_.store(HoldTestStatus::FAILED);

    // Capture diagnostic BEFORE EnterError invalidates feedback snapshots.
    // Never attempt to send a new goal here: UART/ID13 torque may be uncertain.
    if (state_ == MotorInterfaceState::HOMING)
    {
        SharedSnapshotFrame<MotorFeedbackFrame> feedback{};
        const bool feedback_fresh = GetFeedbackFrame(feedback) &&
            ValidateFeedback(feedback.data, esp_timer_get_time());
        const uint32_t id13 = static_cast<uint32_t>(home_id13_verified_.load());
        const uint32_t phase = static_cast<uint32_t>(home_phase_) + 1u;
        home_fault_diagnostic_.store(
            1u | (feedback_fresh ? 2u : 0u) |
            (id13 == static_cast<uint32_t>(HomeId13Verified::OFF) ? 4u : 0u) |
            (phase << 8) | (id13 << 16));
    }

    // PID reset is handled once by EnterState(ERROR).

#if MOTOR_PERF_LOG_ENABLE
    // Count immediate fatal errors, but avoid recounting the
    // failure already recorded by HandleCommunicationFailure().
    if (comm_error_count_ < ERROR_THRESHOLD)
    {
        ++perf_.error_count;
    }
#endif

    ChangeState(MotorInterfaceState::ERROR);
    output_inhibit_ = true;

    ChangeCommState(MotorCommState::IDLE);
    current_motor_index_ = 0;

    ResetReceive();

    cycle_feedback_ = {};

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        motors_[i].SetFeedback(MotorFeedback{});
    }

    feedback_snapshot_.Write(cycle_feedback_);

    // Physical torque may remain ON after partial ARM or communication failure.
    // Safe stop requires later hardware validation.
}

void MotorInterface::CommRxRecovery()
{
    // Discard pending RX bytes.
    const esp_err_t ret = uart_flush_input(uart_num_);

    if (ret != ESP_OK)
    {
        CaptureErrorContext("RX_FLUSH_FAILED", ret);
        EnterError();
        return;
    }

    const int64_t now_us = esp_timer_get_time();

    if (now_us - rx_recovery_start_us_ <
        RX_RECOVERY_US)
    {
        return;
    }

    // Final cleanup before returning to IDLE.
    const esp_err_t final_flush = uart_flush_input(uart_num_);
    if (final_flush != ESP_OK)
    {
        CaptureErrorContext("RX_FLUSH_FAILED", final_flush);
        EnterError();
        return;
    }

    if (rx_cleanup_only_) {
        // No synthetic communication failure or torque/coordinate revalidation.
        ResetReceive(); current_motor_index_=0;
        rx_cleanup_only_=false;
        ChangeCommState(MotorCommState::IDLE);
        return;
    }
    HandleCommunicationFailure();
}

#if MOTOR_PERF_LOG_ENABLE

void MotorInterface::UpdatePerformanceLog()
{
    const int64_t now_us = esp_timer_get_time();

    if (perf_.window_start_us == 0)
    {
        perf_.window_start_us = now_us;
        return;
    }

    const int64_t window_us = now_us - perf_.window_start_us;
    if (window_us < MOTOR_PERF_LOG_PERIOD_US)
    {
        return;
    }

    const double task_hz = static_cast<double>(perf_.task_count) *
        1000000.0 / static_cast<double>(window_us);
    const double cycle_hz = static_cast<double>(perf_.cycle_count) *
        1000000.0 / static_cast<double>(window_us);

    const int64_t cycle_avg_us = (perf_.cycle_count != 0)
        ? perf_.cycle_total_us / perf_.cycle_count : 0;

    ESP_LOGI(TAG,
             "PERF task=%.1fHz cycle=%.1fHz "
             "avg=%lldus max=%lldus "
             "error=%lu timeout=%lu",
             task_hz,
             cycle_hz,
             static_cast<long long>(cycle_avg_us),
             static_cast<long long>(perf_.cycle_max_us),
             static_cast<unsigned long>(perf_.error_count),
             static_cast<unsigned long>(perf_.cycle_timeout_count));

    perf_ = {};
    perf_.window_start_us = now_us;
}

#endif  // MOTOR_PERF_LOG_ENABLE


void MotorInterface::ProcessMotorInitialization()
{
    if (state_ != MotorInterfaceState::INIT)
        return;

    // No UART ownership overlap: this is only invoked during INIT.
    if (init_state_ != MotorInitState::COMPLETE &&
        init_motor_index_ >= MOTOR_COUNT)
    {
        init_state_ = MotorInitState::ERROR;
    }

    switch (init_state_)
    {
        case MotorInitState::START:
            init_motor_index_ = 0;
            init_state_ = MotorInitState::SET_MODE;
            break;

        case MotorInitState::SET_MODE:
        {
            const uint8_t id = motors_[init_motor_index_].GetID();
#if MOTOR_CONTROL_MODE == MOTOR_CONTROL_POSITION

    const esp_err_t err =
        parameter_fsm_.VerifyOperatingMode(
            id, ST3215ParameterFSM::Mode::POSITION);

#elif MOTOR_EEPROM_WRITE_ENABLE

    const esp_err_t err =
        parameter_fsm_.SetOperatingMode(
            id, ST3215ParameterFSM::Mode::PWM_OPEN);

#else

    const esp_err_t err =
        parameter_fsm_.VerifyOperatingMode(
            id, ST3215ParameterFSM::Mode::PWM_OPEN);

#endif
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "INIT mode request failed: servo=%u err=%s",
                         static_cast<unsigned>(id), esp_err_to_name(err));
                init_state_ = MotorInitState::ERROR;
                EnterError();
                return;
            }
            init_state_ = MotorInitState::WAIT_MODE;
            break;
        }

        case MotorInitState::WAIT_MODE:
        {
            const auto result = parameter_fsm_.Poll();

            if (result == ST3215ParameterFSM::Result::SUCCESS)
            {
                init_state_ = MotorInitState::SET_TORQUE_DIAG;
            }
            else if (result == ST3215ParameterFSM::Result::FAILED)
            {
                if (parameter_fsm_.HasValueMismatch())
                {
                    ++init_mismatch_count_;
                    init_mode_mismatch_mask_ |=
                        static_cast<uint8_t>(1u << init_motor_index_);

                    ESP_LOGI(
                        TAG,
                        "INIT mode mismatch accepted for diagnosis: id=%u",
                        static_cast<unsigned>(parameter_fsm_.GetServoID())
                    );

                    init_state_ = MotorInitState::SET_TORQUE_DIAG;
                }
                else
                {
                    ESP_LOGE(
                        TAG,
                        "INIT mode communication failure: id=%u err=%s",
                        static_cast<unsigned>(parameter_fsm_.GetServoID()),
                        esp_err_to_name(parameter_fsm_.GetError())
                    );

                    init_state_ = MotorInitState::ERROR;
                    EnterError();
                }
            }
            break;
        }

        case MotorInitState::SET_TORQUE_DIAG:
        {
            const uint8_t id =
                motors_[init_motor_index_].GetID();

            const esp_err_t err =
                parameter_fsm_.VerifyTorqueEnable(id, false);

            if (err != ESP_OK)
            {
                ESP_LOGE(
                    TAG,
                    "INIT torque read request failed: id=%u",
                    static_cast<unsigned>(id)
                );

                init_state_ = MotorInitState::ERROR;
                EnterError();
                return;
            }

            init_state_ = MotorInitState::WAIT_TORQUE_DIAG;
            break;
        }

        case MotorInitState::WAIT_TORQUE_DIAG:
        {
            const auto result = parameter_fsm_.Poll();

            if (result == ST3215ParameterFSM::Result::SUCCESS)
            {
                init_state_ = MotorInitState::SET_TORQUE_LIMIT;
            }
            else if (result == ST3215ParameterFSM::Result::FAILED)
            {
                if (parameter_fsm_.HasValueMismatch())
                {
                    ++init_torque_on_count_;
                    init_torque_on_mask_ |=
                        static_cast<uint8_t>(1u << init_motor_index_);
                    ESP_LOGW(TAG,
                        "INIT servo=%u torque is ON after MCU restart",
                        static_cast<unsigned>(parameter_fsm_.GetServoID()));
                    init_state_ = MotorInitState::SET_TORQUE_LIMIT;
                }
                else
                {
                    ESP_LOGE(
                        TAG,
                        "INIT torque communication failure: id=%u err=%s",
                        static_cast<unsigned>(parameter_fsm_.GetServoID()),
                        esp_err_to_name(parameter_fsm_.GetError())
                    );

                    init_state_ = MotorInitState::ERROR;
                    EnterError();
                }
            }
            break;
        }


        case MotorInitState::SET_TORQUE_LIMIT:
        {
#if MOTOR_INIT_TORQUE_LIMIT_ENABLE
            const uint8_t id = motors_[init_motor_index_].GetID();
            const esp_err_t err = parameter_fsm_.SetTorqueLimit(
                id, MOTOR_INIT_TORQUE_LIMIT);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "INIT torque-limit request failed: servo=%u err=%s",
                         static_cast<unsigned>(id), esp_err_to_name(err));
                init_state_ = MotorInitState::ERROR;
                EnterError();
                return;
            }
            init_state_ = MotorInitState::WAIT_TORQUE_LIMIT;
#else
            // No torque-limit modification until the limit is chosen for the arm.
            init_state_ = MotorInitState::NEXT_MOTOR;
#endif
            break;
        }

        case MotorInitState::WAIT_TORQUE_LIMIT:
        {
            const auto result = parameter_fsm_.Poll();
            if (result == ST3215ParameterFSM::Result::SUCCESS)
            {
                init_state_ = MotorInitState::NEXT_MOTOR;
            }
            else if (result == ST3215ParameterFSM::Result::FAILED)
            {
                ESP_LOGE(TAG, "INIT torque-limit verification failed: servo=%u err=%s",
                         static_cast<unsigned>(parameter_fsm_.GetServoID()),
                         esp_err_to_name(parameter_fsm_.GetError()));
                init_state_ = MotorInitState::ERROR;
                EnterError();
            }
            break;
        }

        case MotorInitState::NEXT_MOTOR:
            ++init_motor_index_;
            if (init_motor_index_ < MOTOR_COUNT)
            {
                init_state_ = MotorInitState::SET_MODE;
                break;
            }
            if (init_scan_pass_ == 0)
            {
                // Stability check before declaring startup healthy. No servo
                // writes are issued during this read-only two-pass scan.
                init_first_torque_mask_ = init_torque_on_mask_;
                init_first_mode_mask_ = init_mode_mismatch_mask_;
                init_torque_on_mask_ = 0;
                init_mode_mismatch_mask_ = 0;
                init_mismatch_count_ = 0;
                init_torque_on_count_ = 0;
                init_motor_index_ = 0;
                init_scan_pass_ = 1;
                ESP_LOGI(TAG, "INIT first scan complete; verifying all seven servos again");
                init_state_ = MotorInitState::SET_MODE;
                break;
            }
            if (init_first_torque_mask_ != init_torque_on_mask_ ||
                init_first_mode_mask_ != init_mode_mismatch_mask_)
            {
                ESP_LOGE(TAG, "INIT inconsistent scan: torque 0x%02X/0x%02X mode 0x%02X/0x%02X",
                         static_cast<unsigned>(init_first_torque_mask_),
                         static_cast<unsigned>(init_torque_on_mask_),
                         static_cast<unsigned>(init_first_mode_mask_),
                         static_cast<unsigned>(init_mode_mismatch_mask_));
                init_state_ = MotorInitState::ERROR;
                EnterError();
                return;
            }
            boot_torque_on_mask_public_.store(init_torque_on_mask_);
            boot_mode_mismatch_mask_public_.store(init_mode_mismatch_mask_);
            boot_scan_verified_.store(true);
            init_state_ = MotorInitState::COMPLETE;
            break;

        case MotorInitState::COMPLETE:
            // StateInit() performs the transition to READY.
            break;

        case MotorInitState::ERROR:
        default:
            init_state_ = MotorInitState::ERROR;
            EnterError();
            break;
    }
}

bool MotorInterface::ValidateCommand(
    const SharedSnapshotFrame<MotorCommandFrame>& frame,
    int64_t now_us) const
{
    if (!frame.valid)
        return false;

    const int64_t age_us = now_us - frame.timestamp_us;

    return age_us >= 0 && age_us <= COMMAND_TIMEOUT_US;
}

MotorInterface::PreflightResult MotorInterface::CheckEntryFeedback(
    MotorFeedbackFrame& out, int64_t deadline_us, const char* operation)
{
    out = {};
    const int64_t now_us = esp_timer_get_time();
    SharedSnapshotFrame<MotorFeedbackFrame> snapshot{};
    if (!GetFeedbackFrame(snapshot))
    {
        if (now_us < deadline_us)
            return PreflightResult::WAITING;
        ESP_LOGE(TAG, "%s entry preflight timeout: no feedback snapshot", operation);
        return PreflightResult::TIMEOUT;
    }

    // A complete feedback frame may be older than the 30ms per-servo
    // freshness limit at the instant a command is accepted. Treat only
    // this entry-time transient as retryable; do not loosen the limit.
    if (!ValidateFeedback(snapshot.data, now_us))
    {
        if (now_us < deadline_us)
            return PreflightResult::WAITING;
        for (size_t i = 0; i < MOTOR_COUNT; ++i)
        {
            const MotorFeedback& fb = snapshot.data.motors[i];
            const int64_t age_us = now_us - fb.timestamp_us;
            if (!fb.valid || age_us < 0 || age_us > FEEDBACK_TIMEOUT_US)
            {
                ESP_LOGE(TAG,
                    "%s entry preflight timeout: id=%u valid=%u age_us=%lld",
                    operation, static_cast<unsigned>(motors_[i].GetID()),
                    static_cast<unsigned>(fb.valid),
                    static_cast<long long>(age_us));
                break;
            }
        }
        return PreflightResult::TIMEOUT;
    }

    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        if (snapshot.data.motors[i].position < 0 ||
            snapshot.data.motors[i].position > 4095)
        {
            ESP_LOGE(TAG, "%s entry preflight rejected: id=%u pos=%ld",
                operation, static_cast<unsigned>(motors_[i].GetID()),
                static_cast<long>(snapshot.data.motors[i].position));
            return PreflightResult::REJECTED;
        }
    }
    out = snapshot.data;
    return PreflightResult::READY;
}

bool MotorInterface::ValidateFeedback(
    const MotorFeedbackFrame& frame,
    int64_t now_us) const
{
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const MotorFeedback& fb = frame.motors[i];

        if (!fb.valid)
            return false;

        const int64_t age_us = now_us - fb.timestamp_us;

        if (age_us < 0 || age_us > FEEDBACK_TIMEOUT_US)
            return false;
    }

    return true;
}

void MotorInterface::InitializePID()
{
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        motor_pid_[i].SetIntegralLeak(0.3f);
        motor_pid_[i].SetIntegralZone(0.0f); // disable angle-unit I-zone for raw encoder counts
        motor_pid_[i].SetGains(
            PIDGains{0.0f, 0.0f, 0.0f}
        );

        motor_pid_[i].SetLimits(
            PIDLimits{
                -100.0f, 100.0f,
                -1000.0f, 1000.0f
            }
        );

        motor_pid_[i].Reset();
    }
}

bool MotorInterface::ProcessPID(float dt)
{
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        const float target =
            static_cast<float>(
                cycle_command_.motors[i].target_position
            );

        const float actual =
            static_cast<float>(
                cycle_feedback_.motors[i].position
            );

        const float output = motor_pid_[i].Update(
            target,
            actual,
            dt
        );

        if (!std::isfinite(output))
            return false;

        const float limited = std::clamp(
            output,
            static_cast<float>(PWM_MIN),
            static_cast<float>(PWM_MAX)
        );

        cycle_command_.motors[i].output =
            static_cast<int16_t>(std::lround(limited));
    }

    return true;
}

void MotorInterface::ChangeControlValidity(bool valid)
{
    if (control_valid_ == valid)
        return;

    control_valid_ = valid;
    if (!valid)
        ResetPID();
}

void MotorInterface::ResetPID()
{
    for (size_t i = 0; i < MOTOR_COUNT; ++i)
    {
        motor_pid_[i].Reset();
    }

    last_pid_update_us_ = 0;
}
