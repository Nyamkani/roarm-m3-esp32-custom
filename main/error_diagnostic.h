#pragma once
#include <cstdint>
#include <cstdio>
struct ErrorDiagnostic {
    bool valid=false;
    const char* reason="NONE";
    int motor_state=0, comm_state=0, servo_id=0, parameter_result=0;
    int uart_error=0, operation=0;
    uint32_t communication_errors=0;
    int64_t timestamp_us=0, feedback_age_us=-1;
};
inline void FormatErrorDiagnostic(const ErrorDiagnostic& d, char* out, size_t capacity) {
    std::snprintf(out,capacity,
        "{\"valid\":%s,\"reason\":\"%s\",\"motor_state_code\":%d,\"comm_state_code\":%d,"
        "\"servo_id\":%d,\"parameter_result_code\":%d,\"uart_error\":%d,"
        "\"communication_error_count\":%lu,\"feedback_age_us\":%lld,"
        "\"operation_code\":%d,\"timestamp_us\":%lld}",
        d.valid?"true":"false",d.reason,d.motor_state,d.comm_state,d.servo_id,d.parameter_result,
        d.uart_error,(unsigned long)d.communication_errors,(long long)d.feedback_age_us,
        d.operation,(long long)d.timestamp_us);
}
