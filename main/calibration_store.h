#pragma once
#include "calibration_record.h"
#include "esp_err.h"
namespace arm_calibration {
// Startup only, before ServoTask. Never auto erase a full/incompatible NVS partition.
Snapshot Load();
// No JSON registration endpoint. Requires a future measured/approved workflow.
esp_err_t StoreApproved(const CalibrationData&, uint32_t generation, bool physical_approval);
}
