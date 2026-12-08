#!/usr/bin/env python3
"""Run production PARK entry/exit FSM against a fake parameter transport."""
import sys
sys.dont_write_bytecode=True
from parking_sequence_check import block, ROOT
import re, subprocess, tempfile
s=(ROOT/'main/motor_interface.cpp').read_text()
h=(ROOT/'main/motor_interface.h').read_text()
body=block(s,'void MotorInterface::StateParking()')
assert 'PollParkShoulder' not in body and 'SetTorqueEnable' not in body and 'SetGoalPosition' not in body
constants='\n'.join(re.search(r'static constexpr [^;]*\b'+n+r'\b[^;]*;',h).group() for n in ('PARK_TIMEOUT_US','HOME_PARK_STEP_COUNTS','PARK_SHOULDER_COUPLING_TOLERANCE'))
code=r'''
#include "position_settlement.h"
#include "park_stall_compensation.h"
#include "park_shoulder_path.h"
#include <cassert>
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <vector>
#define MOTOR_CONTROL_MODE 1
#define MOTOR_CONTROL_POSITION 1
#define MOTOR_TORQUE_WRITE_ENABLE 1
#define MOTOR_POSITION_OUTPUT_ENABLE 1
#define MOTOR_VENDOR_SHOULDER_PARK_ENABLE 1
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
constexpr int ESP_OK=0;
int64_t esp_timer_get_time(){return 1000;}
struct ST3215ParameterFSM {
 enum class Result{SUCCESS,FAILED,WAITING};
 std::vector<int> reads;
 Result result=Result::SUCCESS;
 int VerifyTorqueEnable(int id,bool on){assert(on);reads.push_back(id);return 0;}
 Result Poll(){return result;}
};
enum class MotorInterfaceState{DISARMING,ERROR};
enum class MotorCommState{IDLE,OTHER};
namespace tracking {enum class Reason{TIMEOUT,NONE};}
struct MotorFeedbackFrame {struct Motor {int position=2047,velocity=0,target_position=0;int64_t timestamp_us=0;} motors[7];};
struct MotorInterface {
    park_stall::Compensation park_stall_;
 park_shoulder::Path park_shoulder_path_;
 static constexpr int PARK_GOALS[7]={2047,1023,3071,3030,2047,2047,2047};
 CONSTANTS
 static constexpr size_t MOTOR_COUNT=7;
 enum class ParkPhase{PREPARE,MOVE};
 enum class PreflightResult{READY,WAITING,FAILED};
 enum class ServoRequest{NONE,OFF};
 struct Request {ServoRequest value=ServoRequest::NONE;ServoRequest exchange(ServoRequest v){auto old=value;value=v;return old;}} servo_request_;
 ST3215ParameterFSM parameter_fsm_;
 bool park_stop_pending_=false,output_inhibit_=true,park_busy_=false,park_goal_busy_=false;
 bool park_command_initialized_=false,park_seed_pending_=false,position_settled_=false,error=false;
 uint8_t park_completed_stages_=0;
 int park_torque_verified_=0,park_stable_count_=0,park_stage_=0;
 int64_t park_last_goal_us_=0,now_us=1000;
 int64_t park_start_us_=0,park_preflight_deadline_us_=0,last_comm_cycle_us_=0;
 ParkPhase park_phase_=ParkPhase::PREPARE;
 MotorCommState comm_state_=MotorCommState::IDLE;
 MotorInterfaceState state_=MotorInterfaceState::ERROR;
 tracking::Reason tracking_reason_=tracking::Reason::NONE;
 MotorFeedbackFrame park_command_,cycle_feedback_,input,park_last_valid_feedback_;
 int timeout_logs=0;void LogParkTimeout()const {}
 PreflightResult preflight=PreflightResult::READY;
 PreflightResult CheckEntryFeedback(MotorFeedbackFrame& f,int64_t,const char*){f=input;return preflight;}
 void RecordPositionTracking(bool,bool,bool,bool){}
 void UpdateCommunicationError(){}
 void ProcessCommunicationFSM(){}
 void EnterError(){error=true;}
 void ResetPositionSettlement(){position_settled_=false;}
 bool ValidateFeedback(const MotorFeedbackFrame&,int64_t){return true;}
 void ChangeState(MotorInterfaceState v){state_=v;}
 void Coupling(int shoulder_sum) { if (std::abs(shoulder_sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE) COUPLING }
 void Seed() SEED
 void StateParking() BODY
};
int main(){
 for(int error : {-13,-12,-5,0,5,9,12,13}) {
  MotorInterface m;m.input.motors[1].position=2000;m.input.motors[2].position=2094+error;
  m.StateParking();m.StateParking();m.StateParking();
  assert((m.parameter_fsm_.reads==std::vector<int>{12,13}));
  assert(m.error==(std::abs(error)>12));
  if(!m.error){assert(m.park_phase_==MotorInterface::ParkPhase::MOVE);assert(m.park_command_.motors[1].target_position==2000);assert(m.park_command_.motors[2].target_position==2094+error);}
 }
 for(auto a : {1013,1021,1023,1033}) for(auto b : {3061,3071,3081}) {
  MotorInterface m;m.input.motors[1].position=a;m.input.motors[2].position=b;
  for(int i=0;i<3;++i)m.StateParking();
  bool safe=std::abs(a+b-4094)<=12;
  assert(m.error!=safe);
  if(safe){
   m.cycle_feedback_=m.input;m.Seed();assert(!m.error);
   assert(m.park_command_.motors[1].target_position==a && m.park_command_.motors[2].target_position==b);
  }
 }
 for(int index : {1,2}) for(int velocity : {-51,51}) {
  MotorInterface m;m.input.motors[1].position=1021;m.input.motors[2].position=3071;
  m.input.motors[index].velocity=velocity;for(int i=0;i<3;++i)m.StateParking();assert(m.error);
  MotorInterface seed;seed.cycle_feedback_.motors[1].position=1021;seed.cycle_feedback_.motors[2].position=3071;
  seed.cycle_feedback_.motors[index].velocity=velocity;seed.Seed();assert(seed.error);
 }
 MotorInterface stale;stale.preflight=MotorInterface::PreflightResult::FAILED;
 stale.input.motors[1].position=1021;stale.input.motors[2].position=3071;
 for(int i=0;i<3;++i){stale.StateParking();}assert(stale.error && !stale.park_command_initialized_);
 MotorInterface actual;actual.input.motors[1].position=3126;actual.input.motors[2].position=977;
 for(int i=0;i<3;++i) { actual.StateParking(); }
 assert(!actual.error);
 actual.cycle_feedback_.motors[1].position=3125;actual.cycle_feedback_.motors[2].position=978;
 actual.Seed();assert(!actual.error&&!actual.park_seed_pending_);
 assert(actual.park_command_.motors[1].target_position==3125 && actual.park_command_.motors[2].target_position==978);
 MotorInterface bad;bad.Coupling(4094+65);assert(bad.error);
 MotorInterface edge;edge.Coupling(4094+64);assert(!edge.error);
 MotorInterface fail;fail.parameter_fsm_.result=ST3215ParameterFSM::Result::FAILED;fail.StateParking();assert(fail.error&&!fail.park_command_initialized_);
 MotorInterface moving;moving.input.motors[1].velocity=51;for(int i=0;i<3;++i)moving.StateParking();assert(moving.error);
 MotorInterface waiting;waiting.preflight=MotorInterface::PreflightResult::WAITING;for(int i=0;i<3;++i)waiting.StateParking();assert(!waiting.park_command_initialized_&&!waiting.error);
 MotorInterface done;done.park_phase_=MotorInterface::ParkPhase::MOVE;
 for(int i=0;i<6;++i){done.position_settled_=true;done.StateParking();}
 assert(done.state_==MotorInterfaceState::DISARMING && done.parameter_fsm_.reads.empty());
}
'''
for key,val in [('CONSTANTS',constants),('BODY',body),('SEED',block(s,'if (park_seed_pending_)')), ('COUPLING',block(s[s.index('void MotorInterface::CommProcess()'):],'if (std::abs(shoulder_sum - 4094) > PARK_SHOULDER_COUPLING_TOLERANCE)'))]:code=re.sub(r'\b'+key+r'\b',lambda _:val,code)
with tempfile.TemporaryDirectory() as d:
 p=__import__('pathlib').Path(d);(p/'test.cpp').write_text(code)
 subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(ROOT/'main'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
print('PASS production PARK: dual torque READ, bounded entry, velocity/stale rejection, staged DISARMING, zero parameter WRITE')
