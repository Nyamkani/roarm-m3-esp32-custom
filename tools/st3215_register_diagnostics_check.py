#!/usr/bin/env python3
"""Compile real ST3215 code with fake UART; no physical ports or motor commands."""
from pathlib import Path
import json
import subprocess
import tempfile

root=Path(__file__).resolve().parents[1]
source=(root/'main/motor_interface.cpp').read_text()
start=source.index('servo_diagnostics::Status MotorInterface::RequestRegisterDiagnostics(')
adapter=source[start:source.index('void MotorInterface::ProcessInterfaceFSM()',start)]
main=(root/'main/main.cpp').read_text()
handler=main[main.index('    // T233:'):main.index('    // T232:')]
assert '233' not in (root/'main/arm_command_interface.cpp').read_text()
assert 'motor_.IsRegisterDiagnosticsBusy() ||' in (root/'main/arm_command_interface.cpp').read_text()
assert 'if (ProcessRegisterDiagnostics()) return;' in source
with tempfile.TemporaryDirectory(prefix='t233-test-') as directory:
    d=Path(directory)
    stubs={
      'esp_err.h': '''#pragma once
using esp_err_t=int;
constexpr int ESP_OK=0,ESP_FAIL=-1,ESP_ERR_INVALID_ARG=1,ESP_ERR_INVALID_STATE=2,ESP_ERR_NOT_SUPPORTED=3,ESP_ERR_TIMEOUT=4,ESP_ERR_INVALID_RESPONSE=5,ESP_ERR_INVALID_CRC=6,ESP_ERR_INVALID_SIZE=7;
const char* esp_err_to_name(esp_err_t);
''',
      'esp_timer.h': '#pragma once\n#include <cstdint>\nint64_t esp_timer_get_time();\n',
      'freertos/FreeRTOS.h': '#pragma once\n#include <cstdint>\nusing TickType_t=uint32_t;\n#define pdMS_TO_TICKS(x) (x)\n',
      'freertos/portmacro.h': '#pragma once\nusing portMUX_TYPE=int;\n#define portMUX_INITIALIZER_UNLOCKED 0\n#define portENTER_CRITICAL(x) ((void)(x))\n#define portEXIT_CRITICAL(x) ((void)(x))\n',
      'esp_log.h': '#pragma once\ninline void fake_log(const char*,const char*,...) {}\n#define ESP_LOGE(...) fake_log(__VA_ARGS__)\n#define ESP_LOGW(...) fake_log(__VA_ARGS__)\n#define ESP_LOGI(...) fake_log(__VA_ARGS__)\n',
      'driver/uart.h': '''#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
using uart_port_t=int;
constexpr int UART_NUM_1=1,UART_NUM_MAX=3;
esp_err_t uart_flush_input(uart_port_t);
esp_err_t uart_wait_tx_done(uart_port_t,TickType_t);
int uart_write_bytes(uart_port_t,const void*,size_t);
int uart_read_bytes(uart_port_t,void*,uint32_t,TickType_t);
'''}
    for name,text in stubs.items():
        p=d/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
    fixture=r'''
#include "shared_snapshot.h"
enum class MotorInterfaceState {DISARMED,ARMED,HOMING,PARKING,ARMING,DISARMING,FAULT_HOLD,ERROR,INIT,BOOT_RECOVERY};
enum class MotorCommState {IDLE,WAIT_RESPONSE,RX_RECOVERY};
enum class ServoRequest {NONE,ON,OFF,HOME,PARK};
struct MotorInterface {
    MotorInterfaceState state_=MotorInterfaceState::DISARMED;
    MotorCommState comm_state_=MotorCommState::IDLE;
    bool torque_off_verified_=true,arm_preview_pending_=false;
    std::atomic<ServoRequest> servo_request_{ServoRequest::NONE};
    std::atomic<bool> register_diagnostic_busy_{false};
    std::atomic<uint8_t> register_diagnostic_request_{0};
    uint32_t register_diagnostic_sequence_=0;
    SharedSnapshot<servo_diagnostics::Snapshot> register_diagnostic_snapshot_{};
    servo_diagnostics::Reader register_diagnostic_reader_{};
    ST3215ParameterFSM parameter_fsm_{};
    MotorInterface() { parameter_fsm_.SetPort(UART_NUM_1); }
    MotorInterfaceState GetState() const {return state_;}
    bool IsTorqueOffVerified() const {return torque_off_verified_;}
    void ChangeCommState(MotorCommState next) {comm_state_=next;}
    servo_diagnostics::Snapshot GetRegisterDiagnostics() {servo_diagnostics::Snapshot s;register_diagnostic_snapshot_.ReadData(s);return s;}
    servo_diagnostics::Status RequestRegisterDiagnostics(uint8_t,uint32_t&);
    bool ProcessRegisterDiagnostics();
};
ADAPTER
MotorInterface motor_interface;
void HandleJsonLine(const char* line) {
    cJSON* root=cJSON_Parse(line); assert(root);
    auto type=cJSON_GetObjectItemCaseSensitive(root,"T");
    HANDLER
    cJSON_Delete(root);
}
void test_motor_adapter() {
    using namespace servo_diagnostics;
    uint32_t seq=0;
    for(auto state:{MotorInterfaceState::ARMED,MotorInterfaceState::HOMING,MotorInterfaceState::PARKING,
        MotorInterfaceState::ARMING,MotorInterfaceState::DISARMING,MotorInterfaceState::FAULT_HOLD,
        MotorInterfaceState::ERROR,MotorInterfaceState::INIT,MotorInterfaceState::BOOT_RECOVERY}) {
        MotorInterface m; m.state_=state;
        assert(m.RequestRegisterDiagnostics(14,seq)==Status::NOT_ALLOWED);
        assert(!m.ProcessRegisterDiagnostics());
    }
    MotorInterface changed; changed.RequestRegisterDiagnostics(14,seq);
    changed.state_=MotorInterfaceState::HOMING;
    assert(!changed.ProcessRegisterDiagnostics());
    assert(changed.GetRegisterDiagnostics().status==Status::NOT_ALLOWED);
    MotorInterface off; off.torque_off_verified_=false;
    assert(off.RequestRegisterDiagnostics(14,seq)==Status::NOT_ALLOWED);
    MotorInterface busy; busy.comm_state_=MotorCommState::WAIT_RESPONSE;
    assert(busy.RequestRegisterDiagnostics(14,seq)==Status::ACCEPTED);
    assert(!busy.ProcessRegisterDiagnostics()); assert(busy.GetRegisterDiagnostics().status==Status::BUSY);
    MotorInterface param; param.parameter_fsm_.BeginRawRead(14,33,1);
    assert(param.RequestRegisterDiagnostics(14,seq)==Status::ACCEPTED);
    assert(!param.ProcessRegisterDiagnostics()); assert(param.GetRegisterDiagnostics().status==Status::BUSY);
    assert(packets.empty());
    for(auto control:{ServoRequest::ON,ServoRequest::HOME,ServoRequest::PARK,ServoRequest::OFF}) {
        MotorInterface m; m.RequestRegisterDiagnostics(14,seq); assert(m.ProcessRegisterDiagnostics());
        assert(m.register_diagnostic_busy_.load());
        uint32_t rejected; assert(m.RequestRegisterDiagnostics(14,rejected)==Status::BUSY);
        m.servo_request_=control; now_us+=1000;
        assert(m.ProcessRegisterDiagnostics()); // finish outstanding READ before release
        assert(!m.register_diagnostic_busy_.load());
        assert(m.GetRegisterDiagnostics().status==Status::FAILED);
        assert(m.servo_request_.load()==control); // coordinator never consumes/executes control
    }
    HandleJsonLine("{\"T\":233,\"id\":14}");
    for(int i=0;i<1000 && motor_interface.register_diagnostic_busy_;++i) {
        motor_interface.ProcessRegisterDiagnostics(); now_us+=1000;
    }
    assert(motor_interface.GetRegisterDiagnostics().status==Status::COMPLETE);
    const auto count=packets.size(); HandleJsonLine("{\"T\":233}"); assert(packets.size()==count);
    for(const char* invalid:{"{\"T\":233,\"id\":14,\"cmd\":1}","{\"T\":233,\"id\":true}",
        "{\"T\":233,\"id\":14.5}","{\"T\":233,\"id\":254}","{\"T\":233,\"id\":14,\"id\":14}",
        "{\"T\":233,\"T\":233}"}) HandleJsonLine(invalid);
    assert(packets.size()==count);
    MotorInterface failed; corruption=1; failed.RequestRegisterDiagnostics(14,seq);
    for(int i=0;i<20 && failed.register_diagnostic_busy_;++i) {failed.ProcessRegisterDiagnostics();now_us+=1000;}
    assert(failed.GetRegisterDiagnostics().status==Status::FAILED);
    assert(failed.comm_state_==MotorCommState::RX_RECOVERY);
    corruption=0;
}
'''.replace('ADAPTER',adapter).replace('HANDLER',handler)
    (d/'motor_diagnostics_adapter.inc').write_text(fixture)
    cjson=root/'managed_components/espressif__cjson/cJSON'
    if not (cjson/'cJSON.c').exists(): cjson=root/'managed_components/espressif__cjson'
    subprocess.run(['gcc','-c',str(cjson/'cJSON.c'),'-o',str(d/'cJSON.o')],check=True)
    exe=d/'test'
    subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror','-I',str(d),'-I',str(root/'main'),'-I',str(cjson),
        str(root/'main/st3215.cpp'),str(root/'main/st3215_parameter_fsm.cpp'),
        str(root/'main/test_st3215_register_diagnostics.cpp'),str(d/'cJSON.o'),'-o',str(exe)],check=True)
    result=subprocess.run([str(exe)],text=True,capture_output=True,check=True)
    replies=[json.loads(line) for line in result.stdout.splitlines()]
    complete,failed,ack,snapshot,*invalid=replies
    assert complete['status']=='COMPLETE' and complete['ok']
    assert complete['values']['goal_position']==2927 and complete['values']['position_p']==32
    assert complete['values']['velocity_limit'] is None and complete['errors']['velocity_limit']=='UNSUPPORTED'
    assert all(t>0 for t in complete['sampled_us'].values())
    assert failed['status']=='FAILED' and not failed['ok'] and failed['errors']['operating_mode']=='TIMEOUT'
    assert ack['status']=='ACCEPTED' and snapshot['status']=='COMPLETE' and ack['request_seq']==snapshot['request_seq']
    assert len(invalid)==6 and all(r['status']=='INVALID_REQUEST' for r in invalid)
    print(result.stderr.strip())
    print('PASS: production T233 JSON schema/strict fields, admission, state/torque gates, busy, control collision, recovery')
