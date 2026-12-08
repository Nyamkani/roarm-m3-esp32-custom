#!/usr/bin/env python3
"""Production error, recovery, INIT and torque verification orchestration on a host.
UART/ParameterFSM and feedback frames are injected mocks; no hardware accessed.
"""
from pathlib import Path
import subprocess,tempfile,sys,json
sys.dont_write_bytecode=True
from parking_sequence_check import block
r=Path(__file__).resolve().parents[1]
s=(r/'main/motor_interface.cpp').read_text()
names=['CaptureErrorContext','EnterError','HandleCommunicationFailure','RecordCommunicationError','UpdateCommunicationError','CommRxRecovery','StateError','StateInit','StateReady','PollTorque','ProcessMotorInitialization']
methods='\n'.join(('bool' if n=='PollTorque' else 'void')+' MotorInterface::'+n+('('+('const char* reason, esp_err_t uart_error' if n=='CaptureErrorContext' else 'bool enabled, bool verify_only' if n=='PollTorque' else '')+')')+block(s,('bool' if n=='PollTorque' else 'void')+' MotorInterface::'+n+'(') for n in names)
stub=r'''
#include "error_diagnostic.h"
#include <atomic>
#include <cassert>
#include <cstring>
#include <cstdio>
#include <cstdint>
#define ESP_LOGE(...)
#define ESP_LOGW(...)
#define ESP_LOGI(...)
#define MOTOR_CONTROL_MODE 1
#define MOTOR_CONTROL_POSITION 1
#define MOTOR_PERF_LOG_ENABLE 0
using esp_err_t=int;constexpr int ESP_OK=0,ESP_FAIL=-1;
int64_t clock_us=100000;int flush_error=0,flush_calls=0;
int64_t esp_timer_get_time(){return clock_us;}
int uart_flush_input(int){++flush_calls;return flush_error;}
constexpr size_t MOTOR_COUNT=7;
enum class MotorInterfaceState{DISARMED,ERROR,INIT,READY,BOOT_RECOVERY,ARMING,DISARMING,HOMING,FAULT_HOLD,PARKING};
enum class MotorCommState{IDLE,WAIT_RESPONSE,RX_RECOVERY};
enum class MotorInitState{START,COMPLETE,ERROR,SET_MODE,WAIT_MODE,SET_TORQUE_DIAG,WAIT_TORQUE_DIAG,SET_TORQUE_LIMIT,WAIT_TORQUE_LIMIT,NEXT_MOTOR};
enum class ServoRequest{NONE,ERROR_RECOVERY};
enum class FaultHoldStatus{IDLE,FAILED};
enum class HoldTestStatus{IDLE,PENDING,CAPTURED,WRITE_SENT,FAILED};
enum class HomeId13Verified{OFF};
enum class HomePhase{PREPARE};
struct MotorFeedback{bool valid=false;int64_t timestamp_us=0;};
struct MotorFeedbackFrame{MotorFeedback motors[7];};
template<class T>struct SharedSnapshotFrame{T data{};};
template<class T>struct Store{T data{};void Write(const T& d){data=d;}};
struct Servo{int id=11;int GetID(){return id;}void SetFeedback(MotorFeedback){}};
struct ST3215ParameterFSM{
 enum class Result{IDLE,BUSY,SUCCESS,FAILED};Result result=Result::SUCCESS;
 enum class Mode{POSITION};
 int reads=0,writes=0,mode_reads=0;bool fail_read=false;
 int VerifyOperatingMode(int,Mode){++mode_reads;result=Result::BUSY;return 0;}
 bool HasValueMismatch(){return false;}
 Result GetResult(){return result;}int GetError(){return fail_read?-1:0;}int GetServoID(){return 11;}
 int VerifyTorqueEnable(int,bool){++reads;result=Result::BUSY;return 0;}
 int SetTorqueEnable(int,bool){++writes;return 0;}
 Result Poll(){result=fail_read?Result::FAILED:Result::SUCCESS;return result;}
};
struct MotorInterface{
 MotorInterfaceState state_=MotorInterfaceState::DISARMED;MotorCommState comm_state_=MotorCommState::IDLE;
 MotorInitState init_state_=MotorInitState::START;unsigned init_motor_index_=0,current_motor_index_=0;
 int uart_num_=1;int64_t rx_recovery_start_us_=0,first_error_us_=0,last_error_us_=0;
 static constexpr int64_t RX_RECOVERY_US=2000,ERROR_WINDOW_US=1000000;
 static constexpr unsigned ERROR_THRESHOLD=3;unsigned comm_error_count_=0;
 bool rx_cleanup_only_=false,output_inhibit_=false,torque_busy_=false,torque_off_verified_=false;
 unsigned torque_index_=0;bool boot_recheck_mode_after_off_=false;
 unsigned init_mismatch_count_=0,init_torque_on_count_=0,init_torque_on_mask_=0,init_mode_mismatch_mask_=0;
 unsigned init_scan_pass_=0,init_first_torque_mask_=0,init_first_mode_mask_=0;
 std::atomic<unsigned> boot_torque_on_mask_public_{0},boot_mode_mismatch_mask_public_{0};
 int park_stage_=0;struct {bool Active(){return false;}} park_stall_;
 std::atomic<bool> session_full_home_{false},initialization_complete_{false},boot_scan_verified_{false},torque_off_public_{false};
 std::atomic<unsigned> application_feedback_ms_{0},home_fault_diagnostic_{0},home_id13_verified_{0};
 std::atomic<ServoRequest> servo_request_{ServoRequest::NONE};
 std::atomic<const char*> move_reason_{"NONE"};
 std::atomic<FaultHoldStatus> fault_hold_status_{FaultHoldStatus::IDLE};
 std::atomic<HoldTestStatus> hold_test_status_{HoldTestStatus::IDLE};HomePhase home_phase_=HomePhase::PREPARE;
 ST3215ParameterFSM parameter_fsm_{};Servo motors_[7];MotorFeedbackFrame cycle_feedback_{};
 Store<MotorFeedbackFrame> feedback_snapshot_;Store<ErrorDiagnostic> error_diagnostic_;ErrorDiagnostic pending_error_{};
 struct Op{int operation=0;};Op GetOperationSnapshot(){return {};}
 void AbortPositionMove(const char*){} void ChangeControlValidity(bool){} void ResetReceive(){}
 bool GetFeedbackFrame(SharedSnapshotFrame<MotorFeedbackFrame>&){return false;}
 bool ValidateFeedback(const MotorFeedbackFrame&,int64_t){return false;}
 void ChangeCommState(MotorCommState n){comm_state_=n;}
 void ChangeState(MotorInterfaceState n){state_=n;if(n==MotorInterfaceState::ERROR){torque_off_verified_=false;initialization_complete_=false;}if(n==MotorInterfaceState::INIT)init_state_=MotorInitState::START;}
 void ProcessMotorInitialization();
 void CaptureErrorContext(const char*,esp_err_t=0);void EnterError();void HandleCommunicationFailure();
 void RecordCommunicationError();void UpdateCommunicationError();void CommRxRecovery();
 void StateError();void StateInit();void StateReady();bool PollTorque(bool,bool);
};
'''
tests=r'''
int main(){
 MotorInterface m;m.comm_state_=MotorCommState::RX_RECOVERY;m.rx_cleanup_only_=true;
 m.comm_error_count_=2;m.CommRxRecovery();assert(m.comm_error_count_==2 && m.comm_state_==MotorCommState::IDLE);
 MotorInterface fault;fault.current_motor_index_=3;fault.motors_[3].id=14;
 fault.cycle_feedback_.motors[3]={true,clock_us-9000};
 for(int i=0;i<3;++i){fault.current_motor_index_=3;fault.cycle_feedback_.motors[3]={true,clock_us-9000};fault.comm_state_=MotorCommState::WAIT_RESPONSE;fault.CaptureErrorContext("READ_TIMEOUT",-7);fault.CommRxRecovery();clock_us+=1000;}
 assert(fault.state_==MotorInterfaceState::ERROR && fault.comm_error_count_==3);
 const auto saved=fault.error_diagnostic_.data;
 assert(saved.valid && saved.servo_id==14 && saved.comm_state==int(MotorCommState::WAIT_RESPONSE));
 assert(saved.uart_error==-7 && saved.communication_errors==3 && saved.feedback_age_us==9000);
 fault.servo_request_=ServoRequest::ERROR_RECOVERY;fault.StateError();
 assert(fault.state_==MotorInterfaceState::INIT && fault.comm_error_count_==0);
 for(int i=0;i<300 && fault.state_==MotorInterfaceState::INIT;++i)fault.StateInit();
 assert(fault.state_==MotorInterfaceState::READY && fault.initialization_complete_);
 for(int i=0;i<7;++i)fault.StateReady();
 assert(fault.state_==MotorInterfaceState::DISARMED && fault.torque_off_verified_);
 assert(fault.parameter_fsm_.reads==21 && fault.parameter_fsm_.mode_reads==14 && fault.parameter_fsm_.writes==0);
 assert(fault.error_diagnostic_.data.timestamp_us==saved.timestamp_us);
 MotorInterface window;window.RecordCommunicationError();clock_us+=1000000;window.RecordCommunicationError();assert(window.comm_error_count_==1);
 clock_us+=1000000;window.UpdateCommunicationError();assert(window.comm_error_count_==0);
 MotorInterface busy;busy.state_=MotorInterfaceState::ERROR;busy.parameter_fsm_.result=ST3215ParameterFSM::Result::BUSY;
 busy.servo_request_=ServoRequest::ERROR_RECOVERY;busy.StateError();assert(busy.state_==MotorInterfaceState::ERROR);
 flush_error=-8;MotorInterface flush;flush.rx_cleanup_only_=true;flush.CommRxRecovery();
 assert(flush.state_==MotorInterfaceState::ERROR && flush.error_diagnostic_.data.uart_error==-8);
 assert(std::strcmp(flush.error_diagnostic_.data.reason,"RX_FLUSH_FAILED")==0);
 flush.servo_request_=ServoRequest::ERROR_RECOVERY;flush.StateError();assert(flush.state_==MotorInterfaceState::ERROR);
 flush_error=0;MotorInterface scan;scan.state_=MotorInterfaceState::ERROR;scan.servo_request_=ServoRequest::ERROR_RECOVERY;
 scan.StateError();scan.parameter_fsm_.fail_read=true;
 for(int i=0;i<10 && scan.state_==MotorInterfaceState::INIT;++i)scan.StateInit();
 assert(scan.state_==MotorInterfaceState::ERROR);
 MotorInterface torque;torque.state_=MotorInterfaceState::READY;torque.parameter_fsm_.fail_read=true;torque.StateReady();
 assert(torque.state_==MotorInterfaceState::ERROR && !torque.torque_off_verified_);
 char json[512];FormatErrorDiagnostic(saved,json,sizeof(json));puts(json);
 puts("PASS production RX/error count/snapshot/T231/StateInit/StateReady orchestration (mock Parameter responses and UART; real two-pass INIT)");
}
'''
with tempfile.TemporaryDirectory(prefix='rx-host-') as tmp:
 p=Path(tmp);(p/'test.cpp').write_text(stub+methods+tests)
 subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I'+str(r/'main'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 out=subprocess.check_output([str(p/'test')],text=True);print(out,end='')
 diagnostic=json.loads(out.splitlines()[0]);assert diagnostic['valid'] and diagnostic['communication_error_count']==3
