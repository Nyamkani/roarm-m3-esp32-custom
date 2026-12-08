// Host-only Fake UART: production ParameterFSM + Trial, no physical serial port.
#include "hardware_calibration_test.h"
#include "shared_snapshot.h"
#include "cJSON.h"
#include <atomic>
#include <cassert>
#include <cmath>
#include <deque>
#include <iostream>
#include <vector>
int64_t now_us = 100000;
int64_t esp_timer_get_time() { return now_us; }
const char* esp_err_to_name(esp_err_t) { return "mock"; }
std::array<uint8_t,256> memory{};
std::deque<uint8_t> rx;
std::vector<std::vector<uint8_t>> packets;
int bad_read = -1, write_mode = 0;
bool wrote = false, fail_post = false, recheck_torque_on = false;
bool bad_checksum = false, bad_post_position = false;
unsigned torque_reads = 0;
esp_err_t uart_flush_input(uart_port_t) { rx.clear(); return ESP_OK; }
esp_err_t uart_wait_tx_done(uart_port_t,TickType_t) { return wrote && write_mode==4 && packets.back()[4]==3 ? ESP_FAIL : ESP_OK; }
int uart_write_bytes(uart_port_t,const void* data,size_t n) {
    const auto* b = static_cast<const uint8_t*>(data);
    packets.emplace_back(b,b+n);
    assert(b[2] >= 11 && b[2] <=17 && b[2]!=12 && b[2]!=13);
    assert(b[4]==2 || b[4]==3);
    if(b[4]==3) {
        assert(b[5]==40 && b[6]==128 && n==8);
        assert(!wrote); wrote=true;
        // Simulated manufacturer result; not a claim about real attached servos.
        memory[31]=0x20;memory[32]=0x08;
        memory[56]=bad_post_position ? 1:0;memory[57]=8;
        if(write_mode==1 || write_mode==4) return int(n);
    } else if (b[5]==bad_read || (wrote && fail_post)) return int(n);
    if(b[4]==2 && b[5]==40) {
        ++torque_reads;
        if(recheck_torque_on && torque_reads>=2) memory[40]=1;
    }
    std::vector<uint8_t> reply{255,255,uint8_t(b[2]+(wrote && write_mode==3 && b[4]==3)),2,
        uint8_t(wrote && write_mode==2 && b[4]==3 ? 4:0)};
    if(b[4]==2) {
        reply[3]=b[6]+2;
        for(unsigned i=0;i<b[6];++i) reply.push_back(memory[b[5]+i]);
    }
    uint8_t sum=0;for(size_t i=2;i<reply.size();++i)sum+=reply[i];reply.push_back(uint8_t(~sum));
    if(bad_checksum) reply.back() ^= 1;
    rx.insert(rx.end(),reply.begin(),reply.end()); return int(n);
}
int uart_read_bytes(uart_port_t,void* data,uint32_t n,TickType_t) {
    auto* b=static_cast<uint8_t*>(data);unsigned count=0;
    while(count<n && count<3 && !rx.empty()){b[count++]=rx.front();rx.pop_front();}return count;
}
void reset() {
    now_us+=100000;memory.fill(0);memory[0]=3;memory[1]=9;memory[3]=9;memory[4]=3;
    memory[31]=0x76;memory[32]=3;memory[55]=1;memory[56]=0xff;memory[57]=7;
    memory[42]=0xff;memory[43]=7;rx.clear();packets.clear();wrote=false;
    bad_read=-1;write_mode=0;fail_post=false;torque_reads=0;recheck_torque_on=false;
    bad_checksum=bad_post_position=false;
}
void run(hardware_calibration::Trial& trial, ST3215ParameterFSM& fsm, bool allowed=true) {
    for(int i=0;i<3000 && trial.Active();++i){trial.Poll(fsm,now_us,allowed);now_us+=1000;}
    assert(!trial.Active());
}
void no_writes(){for(const auto& p:packets)assert(p[4]==2);}
#include "hardware_adapter.inc"
int main() {
    using namespace hardware_calibration;
    using F=ST3215ParameterFSM;
    test_adapter();
    for(uint8_t id:{0,12,13,18,254,255}) {
        reset();F f;f.SetPort(UART_NUM_1);Trial t;
        assert(!t.Begin(id,1,now_us,true,true));
        assert(f.BeginHardwareCalibration(id,true)!=ESP_OK);assert(packets.empty());
    }
    reset();F f;f.SetPort(UART_NUM_1);Trial t;
    assert(!t.Begin(14,1,now_us,false,true));assert(!t.Begin(14,1,now_us,true,false));
    assert(f.BeginHardwareCalibration(14,false)!=ESP_OK);
    uint8_t v=128;
    assert(f.Begin(14,F::Register::TORQUE_ENABLE,&v,1,F::Storage::RAM)==ESP_ERR_INVALID_ARG);
    assert(f.Begin(14,F::Register::POSITION_OFFSET,&v,1,F::Storage::EEPROM)==ESP_ERR_NOT_SUPPORTED);
    assert(f.Begin(14,F::Register::EEPROM_LOCK,&v,1,F::Storage::RAM)==ESP_ERR_NOT_SUPPORTED);
    assert(packets.empty());
    for(uint8_t id:{11,15,16,17}) {
        reset();F single;single.SetPort(UART_NUM_1);Trial trial;
        assert(trial.Begin(id,1,now_us,true,true));run(trial,single);
        assert(std::strcmp(trial.Get().status,"POST_VERIFIED")==0);
    }
    reset();
    assert(t.Begin(14,7,now_us,true,true));run(t,f);
    auto s=t.Get();assert(std::strcmp(s.status,"POST_VERIFIED")==0);
    assert(s.before[4].raw==886 && s.after[4].raw==2080);
    assert(s.before[6].raw==2047 && s.after[6].raw==2048);
    assert(s.write.tx_complete && s.write.ack_received && s.write.id==14);
    assert(s.write.response_id==14 && s.write.response_error==0);
    assert(s.coordinate_uncertain && t.Consumed());
    assert(!t.Begin(15,8,now_us,true,true));
    unsigned writes=0;for(auto& p:packets)if(p[4]==3)++writes;assert(writes==1);
    char json[JSON_CAPACITY];assert(Format(s,json,sizeof(json)));std::cout<<json<<'\n';
    assert(!Format(s,json,20));
    auto largest=s;
    largest.requested_us=largest.completed_us=INT64_MAX;largest.sequence=UINT32_MAX;
    for(auto* samples:{&largest.before,&largest.after}) for(auto& sample:*samples)
        sample={65535,INT64_MAX,ESP_ERR_INVALID_RESPONSE,false,true};
    assert(Format(largest,json,sizeof(json)));
    for(int fault=0;fault<12;++fault) {
        reset();F pf;pf.SetPort(UART_NUM_1);Trial trial;
        bad_read=REGISTERS[fault].address;
        assert(trial.Begin(14,1,now_us,true,true));run(trial,pf);
        assert(std::strcmp(trial.Get().status,"PRE_READ_FAILED")==0);no_writes();
    }
    for(int mode=1;mode<=4;++mode) {
        reset();F pf;pf.SetPort(UART_NUM_1);Trial trial;write_mode=mode;
        assert(trial.Begin(14,1,now_us,true,true));run(trial,pf);
        auto snap=trial.Get();
        assert(std::strcmp(snap.status,mode==2?"WRITE_FAILED":"RESPONSE_UNCERTAIN")==0);
        writes=0;for(auto& p:packets)if(p[4]==3)++writes;assert(writes==1);
        assert(snap.coordinate_uncertain);
        if(mode==1)assert(snap.write.error==ESP_ERR_TIMEOUT);
        if(mode==2)assert(snap.write.response_error==4);
        if(mode==3)assert(snap.write.response_id==15);
    }
    reset();F pf;pf.SetPort(UART_NUM_1);Trial post;fail_post=true;
    assert(post.Begin(14,1,now_us,true,true));run(post,pf);
    assert(std::strcmp(post.Get().status,"POST_READ_FAILED")==0);
    reset();F mf;mf.SetPort(UART_NUM_1);Trial mismatch;bad_post_position=true;
    assert(mismatch.Begin(14,1,now_us,true,true));run(mismatch,mf);
    assert(std::strcmp(mismatch.Get().status,"POST_MISMATCH")==0);
    reset();F crc;crc.SetPort(UART_NUM_1);Trial malformed;bad_checksum=true;
    assert(malformed.Begin(14,1,now_us,true,true));run(malformed,crc);no_writes();
    assert(std::strcmp(malformed.Get().status,"PRE_READ_FAILED")==0);
    reset();F tf;tf.SetPort(UART_NUM_1);Trial torque;memory[40]=1;
    assert(torque.Begin(14,1,now_us,true,true));run(torque,tf);no_writes();
    reset();F rf;rf.SetPort(UART_NUM_1);Trial recheck;recheck_torque_on=true;
    assert(recheck.Begin(14,1,now_us,true,true));run(recheck,rf);no_writes();
    // Stop/control change between actual torque READ and WRITE must suppress WRITE.
    reset();F cf;cf.SetPort(UART_NUM_1);Trial cancel;
    assert(cancel.Begin(14,1,now_us,true,true));
    for(int i=0;i<100 && torque_reads<2;++i){cancel.Poll(cf,now_us,true);now_us+=1000;}
    run(cancel,cf,false);no_writes();
    // Parameter busy cannot steal the UART; no write or automatic retry.
    reset();F bf;bf.SetPort(UART_NUM_1);assert(bf.BeginRawRead(14,31,2)==ESP_OK);
    assert(bf.BeginHardwareCalibration(14,true)==ESP_ERR_INVALID_STATE);
    std::cerr<<"Host sizeof Snapshot="<<sizeof(Snapshot)<<" Trial="<<sizeof(Trial)<<" JSON capacity="<<JSON_CAPACITY<<'\n';
    std::cerr<<"PASS hardware calibration Fake UART, admission, snapshots, one WRITE, no retry/torque/offset/lock writes\n";
}
