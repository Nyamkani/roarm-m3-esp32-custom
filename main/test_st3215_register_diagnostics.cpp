// Host-only fake UART test. Production serializer/parser/ParameterFSM/Reader.
#include "st3215_register_diagnostics.h"
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>
#include <vector>
#include "cJSON.h"

int64_t now_us=100000;
int64_t esp_timer_get_time() { return now_us; }
const char* esp_err_to_name(esp_err_t) { return "mock"; }
std::array<uint8_t,256> memory{};
std::deque<uint8_t> rx;
std::vector<std::vector<uint8_t>> packets;
int corruption=0;
bool fail_tx=false;
esp_err_t uart_flush_input(uart_port_t) { rx.clear(); return ESP_OK; }
esp_err_t uart_wait_tx_done(uart_port_t, TickType_t) { return fail_tx ? ESP_FAIL : ESP_OK; }
int uart_write_bytes(uart_port_t, const void* data, size_t size) {
    const auto* bytes=static_cast<const uint8_t*>(data);
    packets.emplace_back(bytes,bytes+size);
    assert(bytes[4]==2 || bytes[4]==3); // no unexpected instruction
    if(corruption==1 || fail_tx) return int(size);
    std::vector<uint8_t> reply{255,255,uint8_t(bytes[2]+(corruption==2)),2,uint8_t(corruption==5 ? 1:0)};
    if(bytes[4]==2) {
        reply[3]=bytes[6]+2;
        for(unsigned i=0;i<bytes[6];++i) reply.push_back(memory[bytes[5]+i]);
    } else {
        for(size_t i=6;i<size-1;++i) memory[bytes[5]+i-6]=bytes[i];
        if(memory[8]==0) return int(size);
    }
    if(corruption==4) ++reply[3];
    uint8_t sum=0; for(size_t i=2;i<reply.size();++i) sum+=reply[i];
    reply.push_back(uint8_t(~sum) ^ (corruption==3 ? 1:0));
    rx.insert(rx.end(),reply.begin(),reply.end());
    return int(size);
}
int uart_read_bytes(uart_port_t, void* output, uint32_t size, TickType_t) {
    auto* bytes=static_cast<uint8_t*>(output); unsigned n=0;
    while(n<std::min(size,3u) && !rx.empty()) { bytes[n++]=rx.front(); rx.pop_front(); }
    return int(n);
}
void reset_uart() {
    packets.clear(); rx.clear(); corruption=0; fail_tx=false;
    memory.fill(0); memory[8]=1; memory[42]=0x6f; memory[43]=0x0b;
    memory[21]=32; memory[22]=8; memory[23]=4; memory[26]=1; memory[27]=2;
    memory[48]=0xe8; memory[49]=3;
    memory[56]=0x7e; memory[57]=0x09; // present position 2430
    memory[69]=0x23; memory[70]=0x81; // raw signed current bits retained
    memory[60]=0x34; memory[61]=0x04; // load direction bit 10 retained
    memory[62]=120; memory[65]=4;
    memory[31]=0x23; memory[32]=0x08; // raw 2083 => -35, little-endian
    memory[55]=1;
}
void finish(ST3215ParameterFSM& fsm) {
    for(int i=0;i<100 && fsm.GetResult()==ST3215ParameterFSM::Result::BUSY;++i) { fsm.Poll(); now_us+=1000; }
    assert(fsm.GetResult()!=ST3215ParameterFSM::Result::BUSY);
}
void read_only() { for(const auto& p:packets) assert(p[4]==2); }

// Generated from production MotorInterface methods and T233 dispatch block.
#include "motor_diagnostics_adapter.inc"

int main() {
    using Result=ST3215ParameterFSM::Result;
    using namespace servo_diagnostics;
    reset_uart(); ST3215ParameterFSM f; f.SetPort(UART_NUM_1);
    assert(Allowed(31,2) && !Allowed(31,1) && !Allowed(32,1));
    assert(Allowed(55,1) && !Allowed(55,2));
    // Exhaustive wire domain, including reserved bits and both zero representations.
    for(unsigned raw=0;raw<=65535;++raw) {
        const auto d=DecodePositionOffset(raw);
        assert(d.valid==(raw<8192));
        if(d.valid) {
            const int magnitude=(raw & 2047)+((raw & 4096) ? 2048:0);
            assert(d.value==((raw & 2048) ? -magnitude:magnitude));
            assert(std::strcmp(d.encoding,raw<4096 ? "STANDARD":"EXTENDED_UNVERIFIED")==0);
        }
    }
    for(uint8_t id=11;id<=17;++id) for(uint16_t raw:{0,1,2047,2048,2049,4095,4096,6143,6144,8191,8192,65535}) {
        memory[31]=raw&255; memory[32]=raw>>8;
        assert(f.BeginRawRead(id,31,2)==ESP_OK);finish(f);
        const auto v=f.GetRawReadSnapshot();assert(v.valid && v.value==raw && v.id==id);
    }
    for(uint8_t lock:{0,1,128,255}) {
        memory[55]=lock;assert(f.BeginRawRead(14,55,1)==ESP_OK);finish(f);
        assert(f.GetRawReadSnapshot().value==lock && memory[55]==lock);
    }
    read_only();
    for(uint8_t address:{31,55}) for(int fault=1;fault<=6;++fault) {
        reset_uart();corruption=fault==6 ? 0:fault;fail_tx=fault==6;
        assert(f.BeginRawRead(14,address,address==31 ? 2:1)==ESP_OK);finish(f);
        assert(!f.GetRawReadSnapshot().valid);read_only();
    }
    reset_uart();
    assert(f.BeginRawRead(14,21,1)==ESP_OK);
    assert(f.BeginRawRead(14,42,2)==ESP_ERR_INVALID_STATE);
    finish(f); auto p=f.GetRawReadSnapshot();
    assert(p.valid && p.value==32 && p.id==14 && p.address==21 && p.size==1 && p.completed_us>0);
    assert(packets.front()==std::vector<uint8_t>({255,255,14,4,2,21,1,213}));
    assert(f.BeginRawRead(14,42,2)==ESP_OK);
    assert(f.GetRawReadSnapshot().sequence==p.sequence); // Begin cannot erase old result
    finish(f); auto goal=f.GetRawReadSnapshot();
    assert(goal.value==2927 && goal.valid && goal.sequence>p.sequence && p.value==32);
    assert(f.BeginRawRead(254,42,2)==ESP_ERR_INVALID_ARG);
    for(unsigned a=0;a<256;++a) for(unsigned n=1;n<=2;++n) {
        if(Allowed(a,n)) continue;
        auto count=packets.size(); assert(f.BeginRawRead(14,a,n)==ESP_ERR_NOT_SUPPORTED);
        assert(packets.size()==count);
    }
    read_only();
    for(int mode=1;mode<=5;++mode) {
        reset_uart(); corruption=mode;
        assert(f.BeginRawRead(14,42,2)==ESP_OK); finish(f);
        auto failed=f.GetRawReadSnapshot(); assert(!failed.valid);
        assert(failed.error==(mode==1 ? ESP_ERR_TIMEOUT : mode==3 ? ESP_ERR_INVALID_CRC : ESP_ERR_INVALID_RESPONSE));
        assert(packets.size()==1); read_only(); // no retry and absolutely no WRITE
    }
    reset_uart(); fail_tx=true; f.BeginRawRead(14,42,2); finish(f);
    assert(!f.GetRawReadSnapshot().valid); read_only();
    // All supported T233 fields are actual reads; errors stop the entire batch.
    reset_uart(); Reader reader; reader.Begin(14,1,now_us);
    for(int i=0;i<1000 && reader.Active();++i) { reader.Poll(f,now_us,true,true,false); now_us+=1000; }
    auto complete=reader.Get(); assert(complete.status==Status::COMPLETE && packets.size()==REGISTER_COUNT);
    assert(complete.values[1].raw==2927 && complete.values[2].raw==32);
    assert(complete.values[17].raw==2430 && complete.values[18].raw==0x8123);
    assert(complete.values[19].raw==0x434 && complete.values[20].raw==120 && complete.values[21].raw==4);
    for(const auto& v:complete.values) assert(v.valid && v.sampled_us>0 && v.sampled_us<=complete.completed_us);
    read_only(); char output[JSON_CAPACITY]; assert(Format(complete,output,sizeof(output))); std::cout<<output<<'\n';
    assert(complete.values[POSITION_OFFSET_INDEX].raw==2083);
    assert(complete.values[REGISTER_COUNT-1].raw==1);
    std::cerr << "T233 mock duration_us=" << complete.completed_us-complete.requested_us << " bytes=" << std::strlen(output) << '\n';
    // New-register timeout fails the entire batch and preserves previous successes.
    for(uint8_t address:{31,55}) {
        reset_uart();reader.Begin(14,7,now_us);
        for(int i=0;i<1000 && reader.Active();++i) {
            if(packets.size()==(address==31 ? POSITION_OFFSET_INDEX:REGISTER_COUNT-1))corruption=1;
            reader.Poll(f,now_us,true,true,false);now_us+=1000;
        }
        auto failed=reader.Get();assert(failed.status==Status::FAILED);
        char json[JSON_CAPACITY];assert(Format(failed,json,sizeof(json)));
        auto* doc=cJSON_Parse(json);assert(doc);
        const auto* vals=cJSON_GetObjectItem(doc,"values");
        assert(cJSON_IsNull(cJSON_GetObjectItem(vals,address==31 ? "position_offset_raw":"eeprom_lock")));
        const auto* errors=cJSON_GetObjectItem(doc,"errors");
        assert(std::strcmp(cJSON_GetObjectItem(errors,address==31 ? "position_offset_raw":"eeprom_lock")->valuestring,"TIMEOUT")==0);
        if(address==31) {
            assert(cJSON_IsNull(cJSON_GetObjectItem(vals,"position_offset")));
            assert(std::strcmp(cJSON_GetObjectItem(errors,"position_offset")->valuestring,"TIMEOUT")==0);
            const auto* times=cJSON_GetObjectItem(doc,"sampled_us");
            assert(cJSON_GetObjectItem(times,"position_offset")->valuedouble==cJSON_GetObjectItem(times,"position_offset_raw")->valuedouble);
        }
        cJSON_Delete(doc);read_only();
    }
    reset_uart();
    for(uint16_t raw:{0,2048,4095,4096,6143,6144,8191,8192,65535}) {
        auto s=complete;s.values[POSITION_OFFSET_INDEX].raw=raw;
        char json[JSON_CAPACITY];assert(Format(s,json,sizeof(json)));
        auto* doc=cJSON_Parse(json);assert(doc);
        auto* vals=cJSON_GetObjectItem(doc,"values");
        assert(cJSON_GetObjectItem(vals,"position_offset_raw")->valueint==raw);
        auto* decoded=cJSON_GetObjectItem(vals,"position_offset");
        if(raw>8191)assert(cJSON_IsNull(decoded));
        else assert(cJSON_IsNumber(decoded) && decoded->valueint==DecodePositionOffset(raw).value);
        cJSON_Delete(doc);
    }
    auto widest=complete; widest.id=253; widest.sequence=UINT32_MAX;
    widest.requested_us=widest.completed_us=INT64_MAX;
    widest.status=Status::FAILED; widest.reason="CONTROL_PENDING_OR_STATE_CHANGED";
    for(auto& v:widest.values) {v.sampled_us=INT64_MAX;v.valid=false;v.attempted=true;v.error=ESP_ERR_INVALID_RESPONSE;}
    char maximum[JSON_CAPACITY]; assert(Format(widest,maximum,sizeof(maximum)));
    std::cerr << "T233 worst error JSON bytes=" << std::strlen(maximum) << " capacity=" << JSON_CAPACITY << '\n';
    for(auto& v:widest.values){v.valid=true;v.raw=65535;}
    assert(Format(widest,maximum,sizeof(maximum)));
    char small[8]; assert(!Format(complete,small,sizeof(small)));
    reader.Begin(14,2,now_us); corruption=1;
    for(int i=0;i<100 && reader.Active();++i) { reader.Poll(f,now_us,true,true,false); now_us+=1000; }
    assert(reader.Get().status==Status::FAILED && reader.NeedsRecovery());
    assert(!reader.Get().values[0].valid && !reader.Get().values[1].attempted);
    assert(Format(reader.Get(),output,sizeof(output))); std::cout<<output<<'\n'; read_only();
    // One successful field followed by a timeout is never COMPLETE.
    reset_uart(); reader.Begin(14,3,now_us);
    reader.Poll(f,now_us,true,true,false); now_us+=1000;
    reader.Poll(f,now_us,true,true,false);
    assert(reader.Get().values[0].valid);
    corruption=1;
    for(int i=0;i<100 && reader.Active();++i) { reader.Poll(f,now_us,true,true,false); now_us+=1000; }
    assert(reader.Get().status==Status::FAILED && reader.Get().values[0].valid && !reader.Get().values[1].valid);
    // No transaction starts over feedback, during cooldown or a pending control.
    reset_uart(); reader.Begin(14,4,now_us);
    assert(!reader.Poll(f,now_us,true,false,false) && packets.empty());
    assert(!reader.Poll(f,now_us,true,true,true) && packets.empty());
    assert(reader.Get().status==Status::NOT_ALLOWED);
    reader.Begin(14,5,now_us); reader.Poll(f,now_us,true,true,false); now_us+=1000;
    reader.Poll(f,now_us,true,true,false);
    const auto read_count=packets.size();
    assert(!reader.Poll(f,now_us+1000,true,true,false) && packets.size()==read_count);
    reader.Begin(14,6,now_us);
    assert(!reader.Poll(f,now_us+2000000,true,false,false));
    assert(reader.Get().status==Status::FAILED && std::strcmp(reader.Get().reason,"DIAGNOSTIC_TIMEOUT")==0);
    // Existing INIT Verify/ARM Set/RAM readback/EEPROM relock behavior unchanged.
    reset_uart(); assert(f.VerifyOperatingMode(14,ST3215ParameterFSM::Mode::POSITION)==ESP_OK); finish(f);
    assert(f.GetResult()==Result::SUCCESS); read_only();
    assert(f.VerifyTorqueEnable(14,false)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS); read_only();
    assert(f.SetTorqueEnable(14,true)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS && memory[40]==1);
    assert(f.SetTorqueEnable(14,false)==ESP_OK); finish(f); assert(memory[40]==0);
    assert(f.SetOperatingMode(14,ST3215ParameterFSM::Mode::SPEED_CLOSED)==ESP_OK); finish(f);
    assert(f.GetResult()==Result::SUCCESS && memory[33]==1 && memory[55]==1);
    assert(f.SetGoalPosition(14,3000)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS);
    assert(f.VerifyGoalPosition(14,3000)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS);
    memory[56]=0xb8; memory[57]=0x0b;
    assert(f.VerifyPresentPosition(14,3000)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS);
    assert(f.SetTorqueLimit(14,900)==ESP_OK); finish(f); assert(f.GetResult()==Result::SUCCESS);
    // Verify mismatch remains failure, never WRITE.
    packets.clear(); f.VerifyOperatingMode(14,ST3215ParameterFSM::Mode::POSITION); finish(f);
    assert(f.GetResult()==Result::FAILED && f.HasValueMismatch()); read_only();
    memory[8]=0; f.SetTorqueEnable(14,true); finish(f); assert(f.GetResult()==Result::SUCCESS);
    memory[40]=0; // fixture reset, not an on-wire instruction
    reset_uart(); test_motor_adapter(); read_only();
    std::cerr<<"PASS: raw 1/2-byte, exact packet, allowlist, timeout/malformed/ID/CRC/status, snapshots, batch, existing Set/Verify, adapter, JSON; diagnostic WRITE count=0\n";
}
