#include "calibration_store.h"
#include "nvs.h"
#include "nvs_flash.h"
#ifndef ARM_CALIBRATION_REGISTRATION_ENABLE
#define ARM_CALIBRATION_REGISTRATION_ENABLE 0
#endif
namespace arm_calibration {
Snapshot Load() {
    Snapshot s{};
    if(nvs_flash_init()!=ESP_OK){s.reason="NVS_INIT_FAILED";return s;}
    nvs_handle_t h{};const auto open=nvs_open("arm_cal",NVS_READONLY,&h);
    if(open==ESP_ERR_NVS_NOT_FOUND)return s;
    if(open!=ESP_OK){s.reason="NVS_OPEN_FAILED";return s;}
    Record b{};size_t size=b.size();const auto err=nvs_get_blob(h,"reference",b.data(),&size);nvs_close(h);
    if(err==ESP_ERR_NVS_NOT_FOUND)return s;
    if(err!=ESP_OK){s.persisted=err==ESP_ERR_NVS_INVALID_LENGTH;s.reason="NVS_READ_FAILED";return s;}
    return Decode(b.data(),size);
}
esp_err_t StoreApproved(const CalibrationData& data,uint32_t generation,bool physical_approval) {
#if ARM_CALIBRATION_REGISTRATION_ENABLE
    if(!physical_approval || !data.mechanical_reference_verified || !MapperCompatible(data) || generation==0)return ESP_ERR_INVALID_ARG;
    nvs_handle_t h{};auto err=nvs_open("arm_cal",NVS_READWRITE,&h);if(err!=ESP_OK)return err;
    const auto bytes=Encode(data,generation);
    err=nvs_set_blob(h,"reference",bytes.data(),bytes.size());
    if(err==ESP_OK)err=nvs_commit(h);
    nvs_close(h);return err;
#else
    (void)data;(void)generation;(void)physical_approval;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}
}
