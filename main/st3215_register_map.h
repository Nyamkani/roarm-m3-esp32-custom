#pragma once
#include <cstddef>
#include <cstdint>

// Waveshare ST3215 product-linked ST memory table; see diagnostics document.
// Raw unsigned wire values only, NOT inferred PID gains or physical units.
namespace servo_diagnostics {
struct Register { const char* name; uint8_t address, size; bool eeprom; };
inline constexpr Register REGISTERS[] = {
    {"operating_mode",33,1,true}, {"goal_position",42,2,false},
    {"position_p",21,1,true}, {"position_i",23,1,true}, {"position_d",22,1,true},
    {"deadband_positive",26,1,true}, {"deadband_negative",27,1,true},
    {"goal_speed",46,2,false}, {"acceleration",41,1,false},
    {"torque_limit",48,2,false}, {"torque_enable",40,1,false},
    {"max_torque",16,2,true}, {"phase",18,1,true},
    {"firmware_major",0,1,false}, {"firmware_minor",1,1,false},
    {"servo_version_major",3,1,false}, {"servo_version_minor",4,1,false},
    // SRAM feedback: driver reads 56/69; vendor ST table confirms 60/62/65.
    {"present_position",56,2,false}, {"present_current",69,2,false},
    {"present_load",60,2,false}, {"present_voltage",62,1,false},
    {"servo_status",65,1,false},
    {"position_offset_raw",31,2,true}, {"eeprom_lock",55,1,false}
};
inline constexpr size_t REGISTER_COUNT = sizeof(REGISTERS)/sizeof(REGISTERS[0]);
inline constexpr size_t POSITION_OFFSET_INDEX = REGISTER_COUNT - 2;
static_assert(REGISTERS[POSITION_OFFSET_INDEX].address == 31);
struct PositionOffset {
    int value;
    bool valid;
    const char* encoding;
};
// Documented ST table encoding, NOT Present Position/Speed sign-magnitude.
// Extended values are decoded for diagnostics, not certified for this servo version.
inline PositionOffset DecodePositionOffset(uint16_t raw) {
    if (raw > 8191) return {0, false, "INVALID_ENCODING"};
    if (raw < 2048) return {int(raw), true, "STANDARD"};
    if (raw < 4096) return {-int(raw - 2048), true, "STANDARD"};
    if (raw < 6144) return {int(raw - 2048), true, "EXTENDED_UNVERIFIED"};
    return {-int(raw - 4096), true, "EXTENDED_UNVERIFIED"};
}
inline bool Allowed(uint8_t address, size_t size) {
    if (address == 58 && size == 2) return true; // Present Speed, calibration snapshot READ only.
    for (const auto& r : REGISTERS) if (r.address == address && r.size == size) return true;
    return false;
}
}
