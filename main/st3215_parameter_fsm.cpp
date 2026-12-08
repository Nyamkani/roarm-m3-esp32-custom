#include "st3215_parameter_fsm.h"
#include <cstring>

#include "esp_log.h"

static constexpr const char* TAG = "ST3215_INIT";

namespace {
constexpr uint8_t RETURN_LEVEL_ADDR = 8;
constexpr uint8_t TORQUE_ENABLE_ADDR = 40;
constexpr uint8_t EEPROM_LOCK_ADDR = 55;
}

bool ST3215ParameterFSM::IsWrite(Step s)
{
    return s == Step::WRITE_UNLOCK || s == Step::WRITE_VALUE ||
           s == Step::WRITE_LOCK || s == Step::CALIBRATION_WRITE;
}
uint8_t ST3215ParameterFSM::ReadAddress(Step s, uint8_t target)
{
    switch (s) {
    case Step::READ_RETURN_LEVEL: return RETURN_LEVEL_ADDR;
    case Step::READ_TORQUE: return TORQUE_ENABLE_ADDR;
    case Step::WRITE_UNLOCK: case Step::READ_UNLOCK:
    case Step::WRITE_LOCK: case Step::READ_LOCK: return EEPROM_LOCK_ADDR;
    default: return target;
    }
}
uint8_t ST3215ParameterFSM::ReadSize(Step s, uint8_t target_size)
{
    switch (s) {
    case Step::READ_RETURN_LEVEL: case Step::READ_TORQUE:
    case Step::WRITE_UNLOCK: case Step::READ_UNLOCK:
    case Step::WRITE_LOCK: case Step::READ_LOCK: return 1;
    default: return target_size;
    }
}

esp_err_t ST3215ParameterFSM::BeginRawRead(uint8_t id, uint8_t address, size_t size)
{
    if (result_ == Result::BUSY || unlock_may_have_happened_) return ESP_ERR_INVALID_STATE;
    if (id > 0xFD || uart_ == UART_NUM_MAX) return ESP_ERR_INVALID_ARG;
    if (!servo_diagnostics::Allowed(address, size)) return ESP_ERR_NOT_SUPPORTED;
    id_ = id; address_ = address; size_ = static_cast<uint8_t>(size);
    hardware_calibration_ = false;
    raw_read_ = true; verify_only_ = true; ++raw_sequence_;
    error_ = ESP_OK; result_ = Result::BUSY;
    Next(Step::RAW_READ);
    return ESP_OK;
}

esp_err_t ST3215ParameterFSM::BeginHardwareCalibration(uint8_t id, bool approved)
{
    if (!approved || id < 11 || id > 17 || id == 12 || id == 13 || uart_ == UART_NUM_MAX)
        return ESP_ERR_INVALID_ARG;
    if (result_ == Result::BUSY || unlock_may_have_happened_) return ESP_ERR_INVALID_STATE;
    raw_read_ = false; hardware_calibration_ = true;
    id_ = id; address_ = 40; size_ = 1; desired_ = {128, 0};
    return_level_ = 1; // Always seek ACK. Missing ACK remains uncertain, never success.
    calibration_write_ = {}; calibration_write_.id = id;
    calibration_write_.started_us = esp_timer_get_time();
    error_ = ESP_OK; result_ = Result::BUSY;
    Next(Step::CALIBRATION_TORQUE_READ);
    return ESP_OK;
}

void ST3215ParameterFSM::CancelHardwareCalibrationBeforeWrite()
{
    // A READ already on the wire must finish before another owner can use UART.
    if (hardware_calibration_ && result_ == Result::BUSY &&
        !calibration_write_.tx_attempted && io_ == IO::NOT_SENT)
        Fail(ESP_ERR_INVALID_STATE);
}

void ST3215ParameterFSM::FinishRaw(esp_err_t error, uint16_t value)
{
    error_ = error;
    result_ = error == ESP_OK ? Result::SUCCESS : Result::FAILED;
    raw_snapshot_ = {raw_sequence_, id_, address_, size_, value,
                     esp_timer_get_time(), error, error == ESP_OK};
}

esp_err_t ST3215ParameterFSM::Begin(uint8_t id, Register reg,
                                   const uint8_t* data, size_t size,
                                   Storage storage, bool verify_only)
{
    if (result_ == Result::BUSY || unlock_may_have_happened_)
        return ESP_ERR_INVALID_STATE;
    if (id > 0xFD || !data || size == 0 || size > desired_.size())
        return ESP_ERR_INVALID_ARG;
    const auto a = static_cast<uint8_t>(reg);
    const bool valid = (a == 33 && size == 1 && storage == Storage::EEPROM) ||
                       (a == 40 && size == 1 && storage == Storage::RAM) ||
                       (a == 42 && size == 2 && storage == Storage::RAM) ||
                       (a == 56 && size == 2 && storage == Storage::RAM && verify_only) ||
                       (a == 48 && size == 2 && storage == Storage::RAM);
    // ID, baud and zero-offset are excluded from normal runtime settings.
    if (!valid) return ESP_ERR_NOT_SUPPORTED;
    if (a == 33 && data[0] > 3) return ESP_ERR_INVALID_ARG;
    if (a == 40 && data[0] > 1) return ESP_ERR_INVALID_ARG;
    if ((a == 42 || a == 56) &&
        (static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8)) > 4095)
        return ESP_ERR_INVALID_ARG;
    if (a == 48 && (static_cast<uint16_t>(data[0]) |
                    (static_cast<uint16_t>(data[1]) << 8)) > 1000)
        return ESP_ERR_INVALID_ARG;

    hardware_calibration_ = false;
    raw_read_ = false;
    id_ = id; address_ = a; size_ = static_cast<uint8_t>(size);
    desired_ = {}; std::memcpy(desired_.data(), data, size);
    storage_ = storage; verify_only_ = verify_only; return_level_ = 1;
    unlock_may_have_happened_ = false;
    failed_pending_relock_ = false;
    value_mismatch_ = false;
    readback_retry_count_ = 0;
    initial_read_retry_count_ = 0;
    ack_last_rx_us_ = 0;
    ack_discarded_bytes_ = 0;
    error_ = ESP_OK; result_ = Result::BUSY;
    Next(Step::READ_RETURN_LEVEL);
    return ESP_OK;
}

esp_err_t ST3215ParameterFSM::SetOperatingMode(uint8_t id, Mode mode)
{
    const uint8_t value = static_cast<uint8_t>(mode);
    return Begin(id, Register::OPERATING_MODE, &value, 1, Storage::EEPROM);
}
esp_err_t ST3215ParameterFSM::VerifyOperatingMode(uint8_t id, Mode mode)
{
    const uint8_t value = static_cast<uint8_t>(mode);
    return Begin(id, Register::OPERATING_MODE, &value, 1, Storage::EEPROM, true);
}

esp_err_t ST3215ParameterFSM::SetTorqueEnable(uint8_t id, bool enabled)
{
    const uint8_t value = enabled ? 1 : 0;
    return Begin(id, Register::TORQUE_ENABLE, &value, 1, Storage::RAM);
}
esp_err_t ST3215ParameterFSM::VerifyTorqueEnable(uint8_t id, bool enabled)
{
    const uint8_t value = enabled ? 1 : 0;
    return Begin(id, Register::TORQUE_ENABLE, &value, 1, Storage::RAM, true);
}
esp_err_t ST3215ParameterFSM::SetTorqueLimit(uint8_t id, uint16_t limit)
{
    if (limit > 1000) return ESP_ERR_INVALID_ARG;
    const uint8_t value[2] = {static_cast<uint8_t>(limit),
                              static_cast<uint8_t>(limit >> 8)};
    return Begin(id, Register::TORQUE_LIMIT, value, 2, Storage::RAM);
}

esp_err_t ST3215ParameterFSM::SetGoalPosition(uint8_t id, uint16_t p)
{
    if (p > 4095) return ESP_ERR_INVALID_ARG;
    const uint8_t d[2] = {static_cast<uint8_t>(p),static_cast<uint8_t>(p >> 8)};
    return Begin(id,static_cast<Register>(42),d,2,Storage::RAM);
}
esp_err_t ST3215ParameterFSM::VerifyGoalPosition(uint8_t id, uint16_t p)
{
    if (p > 4095) return ESP_ERR_INVALID_ARG;
    const uint8_t d[2] = {static_cast<uint8_t>(p),static_cast<uint8_t>(p >> 8)};
    return Begin(id,static_cast<Register>(42),d,2,Storage::RAM,true);
}
esp_err_t ST3215ParameterFSM::VerifyPresentPosition(uint8_t id, uint16_t p)
{
    if (p > 4095) return ESP_ERR_INVALID_ARG;
    const uint8_t d[2] = {static_cast<uint8_t>(p),static_cast<uint8_t>(p >> 8)};
    return Begin(id,static_cast<Register>(56),d,2,Storage::RAM,true);
}
void ST3215ParameterFSM::Next(Step step)
{
    step_ = step; io_ = IO::NOT_SENT;
    rx_size_ = 0; expected_rx_size_ = 0; expected_params_ = 0;
}
void ST3215ParameterFSM::Fail(esp_err_t error)
{
    if (hardware_calibration_) {
        calibration_write_.error = error;
        calibration_write_.completed_us = esp_timer_get_time();
        error_ = error; result_ = Result::FAILED; return;
    }
    if (raw_read_) { FinishRaw(error); return; }
    ESP_LOGE(TAG,
             "Parameter FSM failure id=%u reg=%u step=%u verify_only=%u "
             "err=%s rx=%u/%u expected_params=%u",
             static_cast<unsigned>(id_), static_cast<unsigned>(address_),
             static_cast<unsigned>(step_), static_cast<unsigned>(verify_only_),
             esp_err_to_name(error), static_cast<unsigned>(rx_size_),
             static_cast<unsigned>(expected_rx_size_),
             static_cast<unsigned>(expected_params_));
    if (error_ == ESP_OK) error_ = error;
    if (unlock_may_have_happened_ &&
        step_ != Step::WRITE_LOCK && step_ != Step::READ_LOCK) {
        failed_pending_relock_ = true;
        Next(Step::WRITE_LOCK);
    } else {
        result_ = Result::FAILED;
    }
}

esp_err_t ST3215ParameterFSM::SendStep()
{
    const bool write = IsWrite(step_);
    if (raw_read_ && (write || step_ != Step::RAW_READ)) return ESP_ERR_INVALID_STATE;
    const uint8_t address = ReadAddress(step_, address_);
    const uint8_t size = ReadSize(step_, size_);
    uint8_t special_value = 0;
    const uint8_t* data = desired_.data();
    if (step_ == Step::WRITE_UNLOCK || step_ == Step::WRITE_LOCK) {
        special_value = (step_ == Step::WRITE_LOCK) ? 1 : 0;
        data = &special_value;
    }
    ST3215Request req{};
    req.command = write ? ST3215Command::WRITE : ST3215Command::READ;
    req.id = id_; req.address = address; req.data_size = size;
    if (write) { req.data = data; req.data_len = size; }
    uint8_t tx[ST3215::MAX_PACKET_SIZE]{};
    size_t tx_size = 0;
    esp_err_t err = ST3215::Serialize(req, tx, sizeof(tx), tx_size);
    if (err != ESP_OK) return err;

    // TX/RX exclusively owned by this task. ST3215 Return Level 1
    // returns a status packet for WRITE; level 0 does not.
    err = uart_flush_input(uart_);
    if (err != ESP_OK) return err;
    if (step_ == Step::WRITE_UNLOCK) unlock_may_have_happened_ = true;
    if (step_ == Step::CALIBRATION_WRITE) calibration_write_.tx_attempted = true;
    const int written = uart_write_bytes(uart_, tx, tx_size);
    if (written < 0 || static_cast<size_t>(written) != tx_size) return ESP_FAIL;
    err = uart_wait_tx_done(uart_, pdMS_TO_TICKS(2));
    if (err != ESP_OK) return err;

    if (step_ == Step::CALIBRATION_WRITE) {
        calibration_write_.tx_complete = true;
        calibration_write_.tx_us = esp_timer_get_time();
    }
    expected_params_ = write ? 0 : size;
    rx_started_us_ = esp_timer_get_time();
    rx_size_ = 0; expected_rx_size_ = 0;
    // ST3215 register 8: level 0 = no WRITE ACK; level 1 = WRITE ACK.
    // Preserve guarded no-ACK path for level 0, validate ACK for level 1.
    io_ = (write && return_level_ == 0)
        ? IO::DRAIN_OPTIONAL_WRITE_ACK : IO::WAIT_REPLY;
    if (io_ == IO::DRAIN_OPTIONAL_WRITE_ACK)
    {
        ack_last_rx_us_ = rx_started_us_;
        ack_discarded_bytes_ = 0;
    }
    return ESP_OK;
}

esp_err_t ST3215ParameterFSM::ReadReply(ST3215Response& response, bool& complete)
{
    complete = false;
    if (esp_timer_get_time() - rx_started_us_ >= RESPONSE_TIMEOUT_US)
        return ESP_ERR_TIMEOUT;
    while (true) {
        size_t wanted = expected_rx_size_ ? expected_rx_size_ : 4;
        if (rx_size_ == wanted) {
            if (step_ == Step::CALIBRATION_WRITE && rx_size_ >= 3)
                calibration_write_.response_id = rx_[2];
            if (!expected_rx_size_) {
                if (rx_[0] != 0xFF || rx_[1] != 0xFF || rx_[2] != id_ ||
                    rx_[3] != static_cast<uint8_t>(expected_params_ + 2))
                {
                    ESP_LOGE(TAG,
                             "Bad response header id=%u step=%u "
                             "bytes=%02X %02X %02X %02X expected_id=%u expected_len=%u",
                             static_cast<unsigned>(id_), static_cast<unsigned>(step_),
                             rx_[0], rx_[1], rx_[2], rx_[3],
                             static_cast<unsigned>(id_),
                             static_cast<unsigned>(expected_params_ + 2));
                    return ESP_ERR_INVALID_RESPONSE;
                }
                expected_rx_size_ = static_cast<size_t>(rx_[3]) + 4;
                continue;
            }
            const esp_err_t err = ST3215::ParseResponse(
                rx_.data(), rx_size_, id_, expected_params_, response);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "Response parse rejected id=%u step=%u err=%s",
                         static_cast<unsigned>(id_), static_cast<unsigned>(step_),
                         esp_err_to_name(err));
                return err;
            }
            if (step_ == Step::CALIBRATION_WRITE) {
                calibration_write_.ack_received = true;
                calibration_write_.response_id = id_;
                calibration_write_.response_error = response.error;
            }
            if (response.error != 0)
            {
                ESP_LOGE(TAG, "Servo status error id=%u step=%u status=0x%02X",
                         static_cast<unsigned>(id_), static_cast<unsigned>(step_),
                         static_cast<unsigned>(response.error));
                return ESP_ERR_INVALID_RESPONSE;
            }
            complete = true;
            return ESP_OK;
        }
        const int n = uart_read_bytes(uart_, rx_.data() + rx_size_,
                                      wanted - rx_size_, 0);
        if (n < 0) return ESP_FAIL;
        if (n == 0) return ESP_OK;
        rx_size_ += static_cast<size_t>(n);
    }
}

esp_err_t ST3215ParameterFSM::DrainOptionalWriteAck(bool& complete)
{
    complete = false;
    const int64_t now_us = esp_timer_get_time();
    if (now_us - rx_started_us_ > WRITE_ACK_MAX_DRAIN_US)
    {
        ESP_LOGE(TAG, "WRITE ACK drain timeout id=%u reg=%u dropped=%u",
                 static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                 static_cast<unsigned>(ack_discarded_bytes_));
        return ESP_ERR_TIMEOUT;
    }

    uint8_t scratch[32]{};
    while (true)
    {
        const int n = uart_read_bytes(uart_, scratch, sizeof(scratch), 0);
        if (n < 0) return ESP_FAIL;
        if (n == 0) break;
        ack_discarded_bytes_ += static_cast<size_t>(n);
        ack_last_rx_us_ = esp_timer_get_time();
    }
    const int64_t after_read_us = esp_timer_get_time();
    if (after_read_us - rx_started_us_ >= WRITE_ACK_GUARD_US &&
        after_read_us - ack_last_rx_us_ >= WRITE_ACK_QUIET_US)
    {
        if (ack_discarded_bytes_ > 0)
            ESP_LOGW(TAG, "Discarded late WRITE ACK bytes id=%u reg=%u count=%u",
                     static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                     static_cast<unsigned>(ack_discarded_bytes_));
        complete = true;
    }
    return ESP_OK;
}

void ST3215ParameterFSM::CompleteStep(const ST3215Response* response)
{
    switch (step_) {
    case Step::CALIBRATION_TORQUE_READ:
        if (response->params[0] != 0) Fail(ESP_ERR_INVALID_STATE);
        else Next(Step::CALIBRATION_WRITE);
        break;
    case Step::CALIBRATION_WRITE:
        calibration_write_.completed_us = esp_timer_get_time();
        result_ = Result::SUCCESS;
        break;
    case Step::RAW_READ:
        FinishRaw(ESP_OK, static_cast<uint16_t>(response->params[0]) |
            (size_ == 2 ? static_cast<uint16_t>(response->params[1]) << 8 : 0));
        break;
    case Step::READ_RETURN_LEVEL:
        return_level_ = response->params[0];
        if (return_level_ > 1) {
            Fail(ESP_ERR_INVALID_STATE); return;
        }
        ESP_LOGI(TAG, "Servo id=%u status return level=%u (WRITE ACK %s)",
                 static_cast<unsigned>(id_),
                 static_cast<unsigned>(return_level_),
                 return_level_ == 1 ? "required" : "not expected");
        Next(Step::READ_CURRENT); break;
    case Step::READ_CURRENT:
    {
        bool matched =
            std::memcmp(response->params, desired_.data(), size_) == 0;

        uint16_t actual = response->params[0];
        uint16_t expected = desired_[0];

        if (size_ == 2)
        {
            actual |=
                static_cast<uint16_t>(response->params[1]) << 8;

            expected |=
                static_cast<uint16_t>(desired_[1]) << 8;
        }

        if (address_ == 56 && verify_only_)
        {
            const int32_t d = static_cast<int32_t>(actual)-static_cast<int32_t>(expected);
            matched = d >= -8 && d <= 8;
        }
        const char* reg_name = "UNKNOWN";

        switch (address_)
        {
            case 33:
                reg_name = "OPERATING_MODE";
                break;

            case 40:
                reg_name = "TORQUE_ENABLE";
                break;
            case 42: reg_name = "GOAL_POSITION"; break;
            case 56: reg_name = "PRESENT_POSITION"; break;

            case 48:
                reg_name = "TORQUE_LIMIT";
                break;

            default:
                break;
        }

        ESP_LOGI(
            TAG,
            "READ id=%u reg=%s actual=%u expected=%u %s",
            static_cast<unsigned>(id_),
            reg_name,
            static_cast<unsigned>(actual),
            static_cast<unsigned>(expected),
            matched ? "MATCH" : "MISMATCH"
        );

        if (matched)
        {
            result_ = Result::SUCCESS;
        }
        else if (verify_only_)
        {
            value_mismatch_ = true;
            Fail(ESP_ERR_INVALID_STATE);
        }
        else if (storage_ == Storage::EEPROM)
        {
            Next(Step::READ_TORQUE);
        }
        else
        {
            Next(Step::WRITE_VALUE);
        }

        break;
    }
    case Step::READ_TORQUE:
        if (response->params[0] != 0) {
            Fail(ESP_ERR_INVALID_STATE);
        } else {
            Next(Step::WRITE_UNLOCK);
        }
        break;
    case Step::WRITE_UNLOCK: Next(Step::READ_UNLOCK); break;
    case Step::READ_UNLOCK:
        if (response->params[0] != 0) Fail(ESP_ERR_INVALID_STATE);
        else Next(Step::WRITE_VALUE);
        break;
    case Step::WRITE_VALUE: Next(Step::READ_VALUE); break;
    case Step::READ_VALUE:
        if (std::memcmp(response->params, desired_.data(), size_) != 0) {
            const uint16_t actual = static_cast<uint16_t>(response->params[0]) |
                (size_ == 2 ? static_cast<uint16_t>(response->params[1]) << 8 : 0);
            const uint16_t expected = static_cast<uint16_t>(desired_[0]) |
                (size_ == 2 ? static_cast<uint16_t>(desired_[1]) << 8 : 0);
            ESP_LOGE(TAG,
                     "RAM/EEPROM readback mismatch id=%u reg=%u actual=%u expected=%u",
                     static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                     static_cast<unsigned>(actual), static_cast<unsigned>(expected));
            if (storage_ == Storage::RAM &&
                readback_retry_count_ < MAX_READBACK_RETRIES)
            {
                ++readback_retry_count_;
                ESP_LOGW(TAG,
                         "Retrying RAM readback only id=%u reg=%u attempt=%u (no new write)",
                         static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                         static_cast<unsigned>(readback_retry_count_));
                Next(Step::READ_VALUE);
                return;
            }
            Fail(ESP_ERR_INVALID_RESPONSE);
        } else if (storage_ == Storage::EEPROM) {
            Next(Step::WRITE_LOCK);
        } else {
            result_ = Result::SUCCESS;
        }
        break;
    case Step::WRITE_LOCK: Next(Step::READ_LOCK); break;
    case Step::READ_LOCK:
        if (response->params[0] != 1) {
            Fail(ESP_ERR_INVALID_STATE);
        } else {
            unlock_may_have_happened_ = false;
            result_ = failed_pending_relock_ ? Result::FAILED : Result::SUCCESS;
        }
        break;
    case Step::DONE: break;
    }
}

ST3215ParameterFSM::Result ST3215ParameterFSM::Poll()
{
    if (result_ != Result::BUSY) return result_;
    if (io_ == IO::NOT_SENT) {
        const esp_err_t err = SendStep();
        if (err != ESP_OK) Fail(err);
        return result_;
    }
    if (io_ == IO::DRAIN_OPTIONAL_WRITE_ACK) {
        bool complete = false;
        const esp_err_t err = DrainOptionalWriteAck(complete);
        if (err != ESP_OK) Fail(err);
        else if (complete) CompleteStep(nullptr);
        return result_;
    }
    ST3215Response response{};
    bool complete = false;
    const esp_err_t err = ReadReply(response, complete);
    if (err != ESP_OK)
    {
        // Before any register WRITE, one malformed or missing response may
        // be retried as a READ only. Never retry a torque WRITE.
        if (step_ == Step::READ_RETURN_LEVEL ||
            step_ == Step::READ_CURRENT ||
            step_ == Step::READ_TORQUE)
        {
            if ((err == ESP_ERR_INVALID_RESPONSE ||
                 err == ESP_ERR_INVALID_CRC ||
                 err == ESP_ERR_TIMEOUT ||
                 err == ESP_ERR_INVALID_SIZE) &&
                initial_read_retry_count_ < MAX_INITIAL_READ_RETRIES)
            {
                ++initial_read_retry_count_;
                ESP_LOGW(TAG,
                         "Retrying initial READ id=%u reg=%u step=%u attempt=%u err=%s",
                         static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                         static_cast<unsigned>(step_),
                         static_cast<unsigned>(initial_read_retry_count_),
                         esp_err_to_name(err));
                Next(step_);
                return result_;
            }
        }
        // A RAM register WRITE may have succeeded even if the following
        // READ packet was malformed or delayed. Never resend the WRITE.
        if (storage_ == Storage::RAM && step_ == Step::READ_VALUE &&
            (err == ESP_ERR_INVALID_RESPONSE || err == ESP_ERR_TIMEOUT) &&
            readback_retry_count_ < MAX_READBACK_RETRIES)
        {
            ++readback_retry_count_;
            ESP_LOGW(TAG,
                     "Retrying RAM readback only id=%u reg=%u attempt=%u err=%s (no new write)",
                     static_cast<unsigned>(id_), static_cast<unsigned>(address_),
                     static_cast<unsigned>(readback_retry_count_),
                     esp_err_to_name(err));
            Next(Step::READ_VALUE);
        }
        else
            Fail(err);
    }
    else if (complete) CompleteStep(&response);
    return result_;
}
