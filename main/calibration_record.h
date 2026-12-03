#pragma once
#include "calibration_data.h"
#include <array>
namespace arm_calibration {
// Canonical little-endian wire representation: no compiler padding/bool ABI.
constexpr size_t kRecordBytes=81;
using Record=std::array<uint8_t,kRecordBytes>;
struct Snapshot {
    bool persisted=false, record_verified=false, mapper_compatible=false, valid=false;
    uint32_t generation=0;
    const char* reason="NOT_FOUND";
    CalibrationData data{};
};
inline bool MapperCompatible(const CalibrationData& d) {
    constexpr int zero[7]={2047,2047,2047,1024,2047,2047,0};
    constexpr int direction[7]={-1,1,-1,1,1,-1,1};
    constexpr int lo[7]={0,1023,1023,1024,1023,0,700};
    constexpr int hi[7]={4095,3071,3071,3071,3071,4095,3396};
    if (!IsStructurallyValid(d) || d.shoulder_pair_sum_raw!=4094) return false;
    for (size_t i=0;i<7;++i) {
        const auto& s=d.servos[i];
        if(s.zero_raw!=zero[i] || s.direction!=direction[i] || s.minimum_raw!=lo[i] || s.maximum_raw!=hi[i]) return false;
    }
    return true;
}
inline uint32_t Crc(const uint8_t* p,size_t n) {
    uint32_t c=0xffffffffu;
    for(size_t i=0;i<n;++i) { c^=p[i]; for(int j=0;j<8;++j)c=(c>>1)^((c&1)?0xedb88320u:0); }
    return ~c;
}
inline Record Encode(const CalibrationData& d,uint32_t generation) {
    Record b{}; size_t n=0;
    auto put=[&](uint32_t v,unsigned bytes){while(bytes--){b[n++]=v&255;v>>=8;}};
    put(0x314c4143,4);put(d.schema_version,4);put(kRecordBytes,4);put(generation,4);
    for(const auto& s:d.servos){put(s.servo_id,1);put(s.zero_raw,2);put(s.direction,1);put(s.minimum_raw,2);put(s.maximum_raw,2);}
    put(d.shoulder_pair_sum_raw,4);put(d.mechanical_reference_verified?1:0,1);
    put(Crc(b.data(),kRecordBytes-4),4);return b;
}
inline Snapshot Decode(const uint8_t* b,size_t size) {
    Snapshot s{};s.persisted=true;s.reason="INVALID_RECORD";
    if(size!=kRecordBytes)return s;
    size_t n=0;auto get=[&](unsigned bytes){uint32_t v=0;for(unsigned j=0;j<bytes;++j)v|=uint32_t(b[n++])<<(8*j);return v;};
    if(get(4)!=0x314c4143 || get(4)!=kSchemaVersion || get(4)!=kRecordBytes)return s;
    s.generation=get(4); CalibrationData d{};
    for(auto& a:d.servos){a.servo_id=get(1);a.zero_raw=get(2);a.direction=static_cast<int8_t>(get(1));a.minimum_raw=get(2);a.maximum_raw=get(2);}
    d.shoulder_pair_sum_raw=get(4);const auto mechanical=get(1);
    if(mechanical>1 || get(4)!=Crc(b,size-4) || !IsStructurallyValid(d))return s;
    d.mechanical_reference_verified=mechanical==1;s.data=d;s.record_verified=true;
    s.mapper_compatible=MapperCompatible(d);
    s.valid=s.mapper_compatible && d.mechanical_reference_verified;
    s.reason=!d.mechanical_reference_verified?"MECHANICAL_UNVERIFIED":!s.mapper_compatible?"MAPPER_MISMATCH":"VALID";
    return s;
}
}
