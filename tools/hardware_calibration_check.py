#!/usr/bin/env python3
"""Production C++ ParameterFSM/Trial/MotorInterface adapter/T242 JSON on Fake UART."""
import ast
import json
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[1]
source=(root/'main/motor_interface.cpp').read_text()
start=source.index('const char* MotorInterface::RequestHardwareCalibration(')
adapter=source[start:source.index('servo_diagnostics::Status MotorInterface::RequestRegisterDiagnostics(',start)]
control_methods='\n'.join(line for line in source.splitlines() if any(
    line.startswith(f'void MotorInterface::RequestServo{name}()') for name in ('On','Park','Home')))
main=(root/'main/main.cpp').read_text()
handler=main[main.index('    // T242:'):main.index('    // T233:')]
assert main.count('type->valuedouble == 242.0')==1
assert '242' not in (root/'main/arm_command_interface.cpp').read_text()
assert 'if (ProcessHardwareCalibration()) return;' in source
assert 'if (IsHardwareCalibrationBlocked()) return "HARDWARE_CALIBRATION_MAINTENANCE";' in source
assert 'if (IsHardwareCalibrationBlocked()) return false;' in source[source.index('bool MotorInterface::RequestServoHomeScoped'):]
for name in ('On','Home','Park'):
    assert f'void MotorInterface::RequestServo{name}() {{ if (IsHardwareCalibrationBlocked()) return;' in source
assert 'nvs_' not in (root/'main/hardware_calibration_test.h').read_text()
# Reuse the checked-in host API stubs, not a second implementation of the driver.
tree=ast.parse((root/'tools/st3215_register_diagnostics_check.py').read_text())
stubs=next(ast.literal_eval(n.value) for n in ast.walk(tree) if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='stubs' for t in n.targets))
fixture=r"""
enum class MotorInterfaceState {DISARMED,ARMED,HOMING,PARKING,ERROR,INIT,READY,BOOT_RECOVERY,ARMING,FAULT_HOLD,DISARMING};
enum class MotorCommState {IDLE,WAIT_RESPONSE,RX_RECOVERY,SEND_REQUEST,NEXT_MOTOR,PROCESS,SYNC_WRITE,COMPLETE};
enum class ServoRequest {NONE,ON,OFF,PARK,HOME};
struct MotorInterface {
 MotorInterfaceState state_=MotorInterfaceState::DISARMED;
 MotorCommState comm_state_=MotorCommState::IDLE;
 uart_port_t uart_num_=UART_NUM_1;
 int current_motor_index_=0;
 bool torque_off_verified_=true,arm_preview_pending_=false;
 std::atomic<bool> torque_off_public_{true},register_diagnostic_busy_{false};
 std::atomic<bool> hardware_calibration_busy_{false},hardware_calibration_consumed_{false};
 std::atomic<uint8_t> hardware_calibration_request_{0};
 std::atomic<ServoRequest> servo_request_{ServoRequest::NONE};
 uint32_t hardware_calibration_sequence_=0;
 hardware_calibration::Trial hardware_calibration_trial_{};
 SharedSnapshot<hardware_calibration::Snapshot> hardware_calibration_snapshot_{};
 ST3215ParameterFSM parameter_fsm_{};
 MotorInterface(){parameter_fsm_.SetPort(UART_NUM_1);}
 auto GetState()const{return state_;}
 bool IsTorqueOffVerified()const{return torque_off_verified_;}
 bool IsPositionMoveBusy()const{return false;}
 bool IsHardwareCalibrationBlocked()const{return hardware_calibration::MaintenanceImage;}
 void RequestServoOn();void RequestServoPark();void RequestServoHome();
 void ChangeCommState(MotorCommState next){if(next==MotorCommState::RX_RECOVERY){rx_cleanup_only_=false;rx_recovery_start_us_=now_us;}comm_state_=next;}
 hardware_calibration::Snapshot GetHardwareCalibration(){hardware_calibration::Snapshot s;hardware_calibration_snapshot_.ReadData(s);return s;}
 const char* RequestHardwareCalibration(uint8_t,bool,uint32_t&);
 bool ProcessHardwareCalibration();
 int feedback_ticks=0, feedback_starts=0; bool feedback_ready=false;
 int64_t comm_cycle_start_us_=0; static constexpr int64_t COMM_TIMEOUT_US=30000;
 void ProcessInterfaceFSM(); void ProcessCommunicationFSM();
 bool ProcessRegisterDiagnostics(){return false;}
 void StateDisarmed(){ProcessCommunicationFSM();}
 void StateInit(){} void StateReady(){} void StateBootRecovery(){} void StateArming(){}
 void StateArmed(){} void StateParking(){} void StateHoming(){} void StateFaultHold(){}
 void StateDisarming(){} void StateError(){}
 bool rx_cleanup_only_=false; int comm_errors=0; int64_t rx_recovery_start_us_=0;
 static constexpr int64_t RX_RECOVERY_US=2000;
 void CaptureErrorContext(const char*,esp_err_t=ESP_OK){}
 void ResetReceive(){}
 void HandleCommunicationFailure(){++comm_errors;comm_state_=MotorCommState::IDLE;}
 void EnterError(){state_=MotorInterfaceState::ERROR;}

 void CommIdle(){++feedback_starts;comm_state_=MotorCommState::WAIT_RESPONSE;}
 void CommWaitResponse(){++feedback_ticks;if(feedback_ready)comm_state_=MotorCommState::COMPLETE;}
 void CommComplete(){comm_state_=MotorCommState::IDLE;}
 void CommRxRecovery();
 void CommSendRequest(){} void CommNextMotor(){} void CommProcess(){} void CommSyncWrite(){}

};
ADAPTER
SCHEDULER
RX_IMPL
CONTROL_METHODS
MotorInterface motor_interface;
void HandleJson(const char* text) {
 cJSON* root=cJSON_Parse(text);assert(root);
 auto* type=cJSON_GetObjectItemCaseSensitive(root,"T");
 HANDLER
 cJSON_Delete(root);
}
void test_scheduler(){
 using namespace hardware_calibration;
 if(!MaintenanceImage)return;
 reset(); uint32_t seq=0; MotorInterface m;
 m.hardware_calibration_busy_=true;
 assert(!m.ProcessHardwareCalibration() && m.hardware_calibration_busy_ && packets.empty());
 m.hardware_calibration_busy_=false;
 m.comm_state_=MotorCommState::WAIT_RESPONSE;
 assert(std::strcmp(m.RequestHardwareCalibration(11,true,seq),"ACCEPTED")==0);
 const auto requested=m.GetHardwareCalibration().requested_us;
 for(int i=0;i<5;++i){now_us+=1000;m.ProcessInterfaceFSM();}
 assert(m.feedback_ticks==5 && packets.empty());
 assert(m.hardware_calibration_request_==11 && m.GetHardwareCalibration().sequence==seq);
 m.feedback_ready=true;now_us+=1000;m.ProcessInterfaceFSM();
 assert(m.comm_state_==MotorCommState::IDLE && packets.empty());
 now_us+=1000;m.ProcessInterfaceFSM();
 assert(m.GetHardwareCalibration().uart_acquired_us==now_us);
 assert(m.GetHardwareCalibration().requested_us==requested && m.feedback_starts==0);
 assert(!packets.empty());
 for(int i=0;i<3000 && m.hardware_calibration_busy_;++i){now_us+=1000;m.ProcessInterfaceFSM();}
 assert(std::strcmp(m.GetHardwareCalibration().status,"POST_VERIFIED")==0);
 assert(m.GetHardwareCalibration().requested_us==requested);
 assert(m.comm_state_==MotorCommState::RX_RECOVERY && m.rx_cleanup_only_);
 now_us+=2000;m.ProcessInterfaceFSM();
 assert(m.comm_state_==MotorCommState::IDLE && m.comm_errors==0);
 now_us+=1000;m.ProcessInterfaceFSM();
 assert(m.feedback_starts==1 && !m.torque_off_verified_);
 assert(m.GetHardwareCalibration().coordinate_uncertain && m.hardware_calibration_consumed_);
 m.ChangeCommState(MotorCommState::RX_RECOVERY);now_us+=2000;m.ProcessInterfaceFSM();
 assert(m.comm_errors==1);
 MotorInterface watchdog;watchdog.comm_state_=MotorCommState::WAIT_RESPONSE;
 watchdog.comm_cycle_start_us_=now_us-30000;
 watchdog.ProcessInterfaceFSM();assert(watchdog.comm_state_==MotorCommState::RX_RECOVERY);
 now_us+=2000;watchdog.ProcessInterfaceFSM();assert(watchdog.comm_errors==1);

 // Distinct pre-acquisition failures never transmit a Calibration WRITE.
 for(int scenario=0;scenario<5;++scenario){
  reset();MotorInterface x;assert(std::strcmp(x.RequestHardwareCalibration(11,true,seq),"ACCEPTED")==0);
  const char* reason="";
  if(scenario==0){x.state_=MotorInterfaceState::ARMED;reason="STATE_CHANGED";}
  if(scenario==1){x.torque_off_verified_=false;reason="TORQUE_OFF_NOT_VERIFIED";}
  if(scenario==2){x.arm_preview_pending_=true;reason="ARM_PREVIEW_PENDING";}
  if(scenario==3){x.register_diagnostic_busy_=true;reason="REGISTER_DIAGNOSTIC_BUSY";}
  if(scenario==4){assert(x.parameter_fsm_.BeginRawRead(11,40,1)==ESP_OK);reason="PARAMETER_BUSY";}
  assert(!x.ProcessHardwareCalibration());assert(packets.empty());
  assert(std::strcmp(x.GetHardwareCalibration().reason,reason)==0);
  assert(x.GetHardwareCalibration().admission.valid && !x.hardware_calibration_busy_);
 }
}
void test_adapter(){
 test_scheduler();
 using namespace hardware_calibration;
 reset();uint32_t seq=0;MotorInterface m;
 if(!MaintenanceImage){assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"TEST_DISABLED")==0);assert(packets.empty());return;}
 m.RequestServoOn();m.RequestServoPark();m.RequestServoHome();
 assert(m.servo_request_==ServoRequest::NONE); // actual production request guards
 for(auto state:{MotorInterfaceState::ARMED,MotorInterfaceState::HOMING,MotorInterfaceState::PARKING,MotorInterfaceState::ERROR}) {
  m.state_=state;assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"NOT_ALLOWED")==0);
 }
 m.state_=MotorInterfaceState::DISARMED;m.torque_off_verified_=false;
 assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"NOT_ALLOWED")==0);
 m.torque_off_verified_=true;
 assert(std::strcmp(m.RequestHardwareCalibration(14,false,seq),"REJECTED")==0);
 for(uint8_t id:{12,13,254})assert(std::strcmp(m.RequestHardwareCalibration(id,true,seq),"REJECTED")==0);
 m.register_diagnostic_busy_=true;assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"BUSY")==0);m.register_diagnostic_busy_=false;
 assert(packets.empty());
 assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"ACCEPTED")==0);
 assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"BUSY")==0);
 m.comm_state_=MotorCommState::WAIT_RESPONSE;
 assert(!m.ProcessHardwareCalibration());assert(packets.empty());
 assert(m.hardware_calibration_request_==14 && m.hardware_calibration_busy_);
 assert(std::strcmp(m.GetHardwareCalibration().status,"WAIT_UART")==0);
 now_us+=hardware_calibration::UART_ACQUIRE_TIMEOUT_US;
 assert(!m.ProcessHardwareCalibration());
 assert(std::strcmp(m.GetHardwareCalibration().reason,"UART_ACQUIRE_TIMEOUT")==0);
 assert(m.GetHardwareCalibration().admission.comm_state==int(MotorCommState::WAIT_RESPONSE));
 m.comm_state_=MotorCommState::IDLE;
 assert(std::strcmp(m.RequestHardwareCalibration(14,true,seq),"ACCEPTED")==0);
 m.servo_request_=ServoRequest::ON;
 assert(!m.ProcessHardwareCalibration());assert(packets.empty());m.servo_request_=ServoRequest::NONE;
 HandleJson("{\"T\":242,\"id\":14,\"approve\":true}");
 for(int i=0;i<3000 && motor_interface.hardware_calibration_busy_;++i){motor_interface.ProcessHardwareCalibration();now_us+=1000;}
 assert(std::strcmp(motor_interface.GetHardwareCalibration().status,"POST_VERIFIED")==0);
 assert(!motor_interface.torque_off_public_);
 const auto n=packets.size();HandleJson("{\"T\":242}");assert(packets.size()==n);
 assert(std::strcmp(motor_interface.RequestHardwareCalibration(14,true,seq),"NOT_ALLOWED")==0);
 for(const char* invalid:{"{\"T\":242,\"id\":14}","{\"T\":242,\"id\":14,\"approve\":false}","{\"T\":242,\"id\":254,\"approve\":true}","{\"T\":242,\"id\":14,\"approve\":1}","{\"T\":242,\"id\":14,\"approve\":true,\"write\":1}"})HandleJson(invalid);
 assert(packets.size()==n);
}
""".replace('RX_IMPL',source[source.index('void MotorInterface::CommRxRecovery()'):source.index('#if MOTOR_PERF_LOG_ENABLE',source.index('void MotorInterface::CommRxRecovery()'))]).replace('SCHEDULER',source[source.index('void MotorInterface::ProcessInterfaceFSM()'):source.index('void MotorInterface::StateInit()')]+source[source.index('void MotorInterface::ProcessCommunicationFSM()'):source.index('void MotorInterface::CommIdle()')]).replace('ADAPTER',adapter).replace('HANDLER',handler).replace('CONTROL_METHODS',control_methods)
with tempfile.TemporaryDirectory(prefix='hwcal-') as temp:
 d=Path(temp)
 for name,text in stubs.items():
  p=d/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
 (d/'hardware_adapter.inc').write_text(fixture)
 cjson=root/'managed_components/espressif__cjson/cJSON'
 if not (cjson/'cJSON.c').exists():cjson=root/'managed_components/espressif__cjson'
 subprocess.run(['gcc','-c',str(cjson/'cJSON.c'),'-o',str(d/'json.o')],check=True)
 for gate in (0,1):
  exe=d/f'test{gate}'
  subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',f'-DMOTOR_HARDWARE_CALIBRATION_TEST_ENABLE={gate}',
   '-I'+str(d),'-I'+str(root/'main'),'-I'+str(cjson),str(root/'main/test_hardware_calibration.cpp'),
   str(root/'main/st3215.cpp'),str(root/'main/st3215_parameter_fsm.cpp'),str(d/'json.o'),'-o',str(exe)],check=True)
  result=subprocess.run([str(exe)],capture_output=True,text=True,check=True)
  replies=[json.loads(line) for line in result.stdout.splitlines()]
  s=replies[-1]
  assert s['before']['values']['position_offset_raw']==886
  assert s['after']['values']['position_offset']==-32
  assert s['write']['tx_complete'] and s['write']['ack_received']
  assert not s['coordinate_alignment_verified']
  assert s['motion_blocked']==bool(gate)
  if gate:
   assert replies[0]['status']=='ACCEPTED' and replies[1]['status']=='POST_VERIFIED'
   assert all(x['status']=='INVALID_REQUEST' for x in replies[2:-1])
  print(f'gate={gate}: '+result.stderr.strip())
  print('JSON bytes:',max(len(line) for line in result.stdout.splitlines()))
