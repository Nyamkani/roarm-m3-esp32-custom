#!/usr/bin/env python3
"""Host-only: real T102 parser, MOVE adapter, settlement and T234 JSON; no hardware.
Artifacts stay in this worktree's build/host-move. Run after IDF configure.
"""
from pathlib import Path
import subprocess, sys, re, json
sys.dont_write_bytecode=True
from parking_sequence_check import block
root=Path(__file__).resolve().parents[1]
d=root/'build/host-move'; d.mkdir(parents=True,exist_ok=True)
s=(root/'main/motor_interface.cpp').read_text()
main=(root/'main/main.cpp').read_text()
adapter=s[s.index('bool MotorInterface::SetPositionMoveSpeed('):s.index('bool MotorInterface::GetFeedbackFrame(')]
completion=block(s[s.index('void MotorInterface::CommComplete()'):],'if (state_ == MotorInterfaceState::ARMED && move_active_)')
evaluate=block(s,'bool MotorInterface::EvaluatePositionSettlement(')
assert s.index('if (!ValidateFeedback(cycle_feedback_, now_us))',s.index('void MotorInterface::CommProcess()')) < s.index('!ProcessPositionMove(now_us)')
assert 'move_epoch_.fetch_add(1)' in block(s,'void MotorInterface::ChangeState(')
assert 'initialization_complete_.store(true)' not in s
assert 'calibration_valid_.store(true)' not in s
(d/'esp_timer.h').write_text('#pragma once\n#include <cstdint>\nint64_t esp_timer_get_time();\n')
(d/'motor_interface.h').write_text(r"""
#pragma once
#include "position_move.h"
#include "position_settlement.h"
#include "joint_mapper.h"
#include <atomic>
#include <functional>
inline std::function<void()> after_publish;
#define MOTOR_CONTROL_POSITION 1
#define MOTOR_CONTROL_MODE 1
#define MOTOR_TORQUE_WRITE_ENABLE 1
#define MOTOR_POSITION_OUTPUT_ENABLE 1
#define MOTOR_VENDOR_SHOULDER_PARK_ENABLE 1
#define MOTOR_HOME_EXECUTION_ENABLE 0
inline int64_t clock_us=10000;
inline int64_t esp_timer_get_time(){return clock_us;}
constexpr unsigned MOTOR_COUNT=7;
struct MotorFeedbackFrame {struct F{int position=2047,velocity=0;int64_t timestamp_us=10000;bool valid=true;} motors[7];};
struct MotorCommandFrame {struct C{int target_position=2047;} motors[7];};
template<class T> struct SharedSnapshotFrame{T data{};uint32_t seq=0;int64_t timestamp_us=0;bool valid=false;};
template<class T> struct SharedSnapshot{
 SharedSnapshotFrame<T> value;
 void Write(const T& t){value.data=t;value.seq++;value.timestamp_us=clock_us;value.valid=true;if(after_publish)after_publish();}
 bool Read(SharedSnapshotFrame<T>& v){v=value;return v.valid;}
 bool ReadData(T& v){v=value.data;return value.valid;}
};
enum class MotorInterfaceState{INIT,DISARMED,ARMING,ARMED,PARKING,HOMING,FAULT_HOLD,DISARMING,BOOT_RECOVERY,ERROR};
enum class ServoRequest{NONE,OFF,PARK,HOME};
struct MotorInterface {
 MotorInterfaceState state_=MotorInterfaceState::ARMED;
 enum class HoldTestStatus{IDLE,PENDING,CAPTURED,WRITE_SENT,FEEDBACK_STABLE};
 std::atomic<HoldTestStatus> hold_test_status_{HoldTestStatus::IDLE};
 bool initialized=true,calibrated=true,fresh=true,diagnostic=false;
 int offs=0,errors=0;
 std::atomic<ServoRequest> servo_request_{ServoRequest::NONE};
 SharedSnapshot<position_move::Request> move_request_;
 std::atomic<int> move_speed_{position_move::SPEED_DEFAULT};
 std::atomic<position_move::Status> move_status_{position_move::Status::IDLE};
 std::atomic<uint32_t> move_epoch_{0};
 position_move::Limiter move_trajectory_;
 bool move_active_=false,move_finished_=false;
 uint32_t move_processed_seq_=0;
 std::atomic<position_move::Status> move_request_status_{position_move::Status::IDLE};
 std::atomic<const char*> move_reason_{"NONE"};int64_t move_deadline_us_=0;
 MotorCommandFrame hold_command_,cycle_command_;
 MotorFeedbackFrame cycle_feedback_;
 position_settlement::Observer position_settlement_;
 bool cycle_write_sent_=true;
 static constexpr int64_t FEEDBACK_TIMEOUT_US=30000;
 static constexpr int PARK_MAX_TRACKING_ERROR=160;
 MotorInterfaceState GetState(){return state_;}
 bool CanExecuteMove(){return state_==MotorInterfaceState::ARMED && initialized && calibrated;}
 bool IsRegisterDiagnosticsBusy(){return diagnostic;}
 bool GetRawEncoderSnapshot(MotorFeedbackFrame& f,int64_t& age){f=cycle_feedback_;age=0;return fresh;}
 bool ValidateFeedback(const MotorFeedbackFrame&,int64_t){return fresh;}
 void EnterError(){move_status_=position_move::Status::UNKNOWN;++errors;state_=MotorInterfaceState::ERROR;move_active_=false;move_finished_=false;move_epoch_++;}
 void ResetPositionSettlement(){position_settlement_.Reset();}
 void RequestServoOff(){++offs;servo_request_=ServoRequest::OFF;}
 void RequestServoOn(){}
 void RequestServoPark(){servo_request_=ServoRequest::PARK;}
 bool RequestHomeHoldAbort(){return false;}
 bool SetJointTargets(const JointAngles&){return false;}
 bool GetJointFeedback(JointAngles&){return false;}
 bool RequestPositionMove(const JointAngles&);
 bool SetPositionMoveSpeed(int);
 bool ProcessPositionMove(int64_t);
 position_move::Status GetPositionMoveRequestStatus(){return move_request_status_;}
 const char* GetPositionMoveReason(){return move_reason_;}
 int GetPositionMoveSpeed(){return move_speed_;}
 position_move::Status GetPositionMoveStatus(){return move_status_;}
 bool EvaluatePositionSettlement(const MotorCommandFrame& goals,uint8_t mask) EVALUATE
 void Complete() COMPLETION
 // Simulate successful position packet then independently fresh feedback.
 void FeedbackTick(){
   for(unsigned i=0;i<7;++i){
     cycle_command_.motors[i].target_position=hold_command_.motors[i].target_position;
     position_settlement_.Transmitted(i,hold_command_.motors[i].target_position,true,clock_us);
     cycle_feedback_.motors[i].position=hold_command_.motors[i].target_position;
     cycle_feedback_.motors[i].timestamp_us=clock_us;
   }
 }
};
""".replace('EVALUATE',evaluate).replace('COMPLETION',completion))
for file in ('arm_command_interface.cpp','arm_command_interface.h'):
 (d/file).write_text((root/'main'/file).read_text())
handler=main[main.index('    // T240 ('):main.index('    // T233:')]
fixture=r"""
#include "arm_command_interface.h"
#include "cJSON.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
ADAPTER
MotorInterface motor_interface;
void SpeedJson(const char* text){auto root=cJSON_Parse(text);const cJSON* type=cJSON_GetObjectItemCaseSensitive(root,"T");HANDLER cJSON_Delete(root);}
const char* target=R"({"T":102,"base":0.1,"shoulder":0.1,"elbow":1.7,"wrist":0,"roll":0,"hand":3.14})";
void trajectory_tests(){
 position_move::Goals a{2047,2047,2047,2047,2047,2047,2047},b{2147,2100,1994,2200,2000,2050,2000};
 for(int speed: {10,100,300}) {
  position_move::Limiter t;assert(t.Begin(a,b,speed,0));auto old=t.Current();
  assert(old==a);
  for(int64_t now=10000;now<=20000000;now+=10000){
   assert(t.Advance(now));for(unsigned i=0;i<7;++i)assert(std::abs(t.Current()[i]-old[i])<=5);
   assert(t.Current()[1]+t.Current()[2]==4094);old=t.Current();
  }
  assert(t.Current()==b);
 }
 position_move::Limiter t;assert(!t.Begin(a,b,301,0));assert(!t.Begin(a,b,9,0));
 assert(t.Begin(a,b,300,100));assert(t.Advance(1000000));
 for(unsigned i=0;i<7;++i)assert(std::abs(t.Current()[i]-a[i])<=5);
 assert(!t.Advance(999999));
 position_move::Limiter irregular;assert(irregular.Begin(a,b,100,0));
 assert(irregular.Advance(5000));assert(irregular.Current()==a);
 assert(irregular.Advance(10000));assert(irregular.Current()[3]==a[3]+1);
 assert(irregular.Advance(25000));assert(irregular.Current()[3]==a[3]+2);
 assert(irregular.Advance(30000));assert(irregular.Current()[3]==a[3]+3);
 auto offset=a;offset[2]+=5;assert(t.Begin(offset,b,100,0));
 auto near=a;near[2]+=5;assert(!t.Begin(near,a,100,0));
 auto bad=a;bad[2]+=13;assert(!t.Begin(bad,b,100,0));
}
int main(){
 trajectory_tests();
 using R=ArmCommandInterface::CommandResult;
 MotorInterface m;ArmCommandInterface parser(m);
 assert(parser.HandleJsonCommand("{bad")==R::INVALID_JSON);
 assert(parser.HandleJsonCommand(R"({"T":1041,"x":100,"y":0,"z":100,"t":0,"r":0,"g":3})")==R::MOTOR_UNAVAILABLE);
 assert(parser.HandleJsonCommand(R"({"T":102,"base":1e999,"shoulder":0,"elbow":1,"wrist":0,"roll":0,"hand":3})")==R::INVALID_TARGET);
 assert(parser.HandleJsonCommand(R"({"T":102,"base":true,"shoulder":0,"elbow":1,"wrist":0,"roll":0,"hand":3})")==R::INVALID_TARGET);
 assert(parser.HandleJsonCommand(R"({"T":102,"base":0})")==R::INVALID_TARGET);
 assert(parser.HandleJsonCommand(R"({"T":102,"base":0,"shoulder":0,"elbow":1,"wrist":0,"roll":0,"hand":3,"spd":2})")==R::INVALID_TARGET);
 assert(parser.HandleJsonCommand(R"({"T":102,"base":0,"shoulder":99,"elbow":1,"wrist":0,"roll":0,"hand":3})")==R::INVALID_TARGET);
#if MOTOR_POSITION_MOVE_OUTPUT_ENABLE
 for(auto state:{MotorInterfaceState::DISARMED,MotorInterfaceState::PARKING,MotorInterfaceState::HOMING,MotorInterfaceState::FAULT_HOLD,MotorInterfaceState::ERROR}) {
   m.state_=state;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);
 }
 m.state_=MotorInterfaceState::ARMED;
 m.hold_test_status_=MotorInterface::HoldTestStatus::CAPTURED;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.hold_test_status_=MotorInterface::HoldTestStatus::IDLE;
 m.initialized=false;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.initialized=true;
 m.calibrated=false;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.calibrated=true;
 m.fresh=false;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.fresh=true;
 m.diagnostic=true;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.diagnostic=false;
 m.servo_request_=ServoRequest::PARK;assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);m.servo_request_=ServoRequest::NONE;
 assert(parser.HandleJsonCommand(target)==R::ACCEPTED);
 assert(m.GetPositionMoveStatus()==position_move::Status::ACCEPTED);
 assert(m.ProcessPositionMove(clock_us));assert(m.GetPositionMoveStatus()==position_move::Status::RUNNING);
 for(int i=0;i<400;++i){
   clock_us+=10000;
   if(i%20==0)assert(parser.HandleJsonCommand(target)==R::ACCEPTED);
   assert(m.ProcessPositionMove(clock_us));m.FeedbackTick();m.Complete();
 }
 assert(m.GetPositionMoveStatus()==position_move::Status::SETTLED && !m.move_active_);
 clock_us+=2000000;assert(m.ProcessPositionMove(clock_us));assert(m.errors==0 && m.offs==0);
 assert(parser.HandleJsonCommand(target)==R::ACCEPTED);assert(m.ProcessPositionMove(clock_us));assert(!m.move_active_);
 MotorInterface priority;ArmCommandInterface pp(priority);
 assert(pp.HandleJsonCommand(target)==R::ACCEPTED);assert(priority.ProcessPositionMove(clock_us));
 priority.servo_request_=ServoRequest::PARK;auto held=priority.hold_command_.motors[0].target_position;
 clock_us+=10000;assert(priority.ProcessPositionMove(clock_us));
 assert(priority.errors==0 && priority.hold_command_.motors[0].target_position==held);
 MotorInterface lost;ArmCommandInterface pl(lost);
 assert(pl.HandleJsonCommand(target)==R::ACCEPTED);assert(lost.ProcessPositionMove(clock_us));
 lost.calibrated=false;assert(!lost.ProcessPositionMove(clock_us));assert(lost.errors && !lost.offs);
 MotorInterface tracking;ArmCommandInterface pk(tracking);
 assert(pk.HandleJsonCommand(target)==R::ACCEPTED);assert(tracking.ProcessPositionMove(clock_us));
 tracking.cycle_feedback_.motors[0].position+=161;assert(!tracking.ProcessPositionMove(clock_us));assert(tracking.errors && !tracking.offs);
 MotorInterface immediate;ArmCommandInterface pi(immediate);
 after_publish=[&](){assert(immediate.ProcessPositionMove(clock_us));};
 assert(pi.HandleJsonCommand(target)==R::ACCEPTED);after_publish={};
 assert(immediate.GetPositionMoveStatus()==position_move::Status::RUNNING);
 MotorInterface oneshot;ArmCommandInterface po(oneshot);
 assert(po.HandleJsonCommand(target)==R::ACCEPTED);assert(oneshot.ProcessPositionMove(clock_us));
 clock_us+=1000001;assert(oneshot.ProcessPositionMove(clock_us));
 assert(oneshot.errors==0 && oneshot.offs==0);
 for(int i=0;i<300;++i){clock_us+=10000;assert(oneshot.ProcessPositionMove(clock_us));oneshot.FeedbackTick();oneshot.Complete();}
 assert(oneshot.GetPositionMoveStatus()==position_move::Status::SETTLED);
 MotorInterface update;ArmCommandInterface pu(update);
 assert(pu.HandleJsonCommand(target)==R::ACCEPTED);assert(update.ProcessPositionMove(clock_us));
 for(int i=0;i<10;++i){clock_us+=10000;assert(update.ProcessPositionMove(clock_us));update.FeedbackTick();}
 auto prior=update.hold_command_;
 const char* replacement=R"({"T":102,"base":-0.3,"shoulder":-0.2,"elbow":1.9,"wrist":0,"roll":0,"hand":3.14})";
 for(auto& fb:update.cycle_feedback_.motors)fb.velocity=60;
 assert(pu.HandleJsonCommand(replacement)==R::ACCEPTED);assert(update.ProcessPositionMove(clock_us));
 for(unsigned i=0;i<7;++i)assert(update.hold_command_.motors[i].target_position==prior.motors[i].target_position);
 assert(pu.HandleJsonCommand(R"({"T":102,"base":99,"shoulder":0,"elbow":1,"wrist":0,"roll":0,"hand":3})")==R::INVALID_TARGET);
 for(auto& fb:update.cycle_feedback_.motors)fb.velocity=0;
 for(int i=0;i<400;++i){clock_us+=10000;assert(update.ProcessPositionMove(clock_us));update.FeedbackTick();update.Complete();}
 assert(update.GetPositionMoveStatus()==position_move::Status::SETTLED);
 JointAngles expected{};expected.base=-0.3f;expected.shoulder=-0.2f;expected.elbow=1.9f;expected.gripper=3.14f;
 ServoPositions mapped{};assert(JointMapper::ToServoPositions(expected,mapped));
 for(unsigned i=0;i<7;++i)assert(update.hold_command_.motors[i].target_position==mapped.counts[i]);
 MotorInterface rejected;ArmCommandInterface pr(rejected);
 assert(pr.HandleJsonCommand(target)==R::ACCEPTED);rejected.cycle_feedback_.motors[0].velocity=51;
 assert(rejected.ProcessPositionMove(clock_us));assert(rejected.GetPositionMoveStatus()==position_move::Status::REJECTED);
 rejected.cycle_feedback_.motors[0].velocity=0;
 assert(rejected.ProcessPositionMove(clock_us));assert(!rejected.move_active_); // no automatic retry
 assert(pr.HandleJsonCommand(target)==R::ACCEPTED);assert(rejected.ProcessPositionMove(clock_us));assert(rejected.move_active_);
 MotorInterface epoch;ArmCommandInterface pe(epoch);assert(pe.HandleJsonCommand(target)==R::ACCEPTED);
 ++epoch.move_epoch_;assert(epoch.ProcessPositionMove(clock_us));assert(!epoch.move_active_);
 MotorInterface coupling;ArmCommandInterface pc(coupling);
 assert(pc.HandleJsonCommand(target)==R::ACCEPTED);assert(coupling.ProcessPositionMove(clock_us));
 coupling.cycle_feedback_.motors[2].position+=33;assert(!coupling.ProcessPositionMove(clock_us));
 assert(std::strcmp(coupling.GetPositionMoveReason(),"FEEDBACK_ERROR")==0);
 MotorInterface watchdog;ArmCommandInterface pw(watchdog);assert(pw.HandleJsonCommand(target)==R::ACCEPTED);assert(watchdog.ProcessPositionMove(clock_us));
 clock_us=watchdog.move_deadline_us_+1;assert(pw.HandleJsonCommand(target)==R::ACCEPTED);
 assert(!watchdog.ProcessPositionMove(clock_us));assert(watchdog.errors && !watchdog.offs);
#else
 assert(parser.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);
 assert(!m.move_request_.value.valid);assert(m.offs==0);
 position_move::Request injected;injected.goals={2047,2047,2047,2047,2047,2047,2047};
 m.move_request_.Write(injected);assert(m.ProcessPositionMove(clock_us));assert(!m.move_active_);
#endif
 SpeedJson("{\"T\":240}");
 SpeedJson("{\"T\":240,\"max_speed\":300}"); // ARMED: configuration rejected
 SpeedJson("{\"T\":234}");
 motor_interface.state_=MotorInterfaceState::DISARMED;SpeedJson("{\"T\":240,\"max_speed\":300}");SpeedJson("{\"T\":234,\"counts_per_second\":250}");
 assert(motor_interface.GetPositionMoveSpeed()==250);
 SpeedJson("{\"T\":234,\"counts_per_second\":301}");assert(motor_interface.GetPositionMoveSpeed()==250);
 SpeedJson("{\"T\":234,\"counts_per_second\":true}");
 SpeedJson("{\"T\":234,\"counts_per_second\":100,\"counts_per_second\":200}");
 motor_interface.state_=MotorInterfaceState::ARMED;SpeedJson("{\"T\":234,\"counts_per_second\":100}");assert(motor_interface.GetPositionMoveSpeed()==250);
 std::cout<<"PASS production parser/adapter/settlement, speed JSON, gate="<<MOTOR_POSITION_MOVE_OUTPUT_ENABLE<<"\n";
}
""".replace('ADAPTER',adapter).replace('HANDLER',handler)
(d/'test.cpp').write_text(fixture)
cjson=root/'managed_components/espressif__cjson/cJSON'
subprocess.run(['gcc','-c',str(cjson/'cJSON.c'),'-o',str(d/'cJSON.o')],check=True)
for gate in (0,1):
 exe=d/f'test-{gate}'
 subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',f'-DMOTOR_POSITION_MOVE_OUTPUT_ENABLE={gate}',
   '-I',str(d),'-I',str(root/'main'),'-I',str(cjson),str(d/'test.cpp'),str(d/'arm_command_interface.cpp'),
   str(root/'main/joint_mapper.cpp'),str(root/'main/arm_kinematics.cpp'),str(d/'cJSON.o'),'-o',str(exe)],check=True)
 output=subprocess.check_output([str(exe)],text=True)
 replies=[json.loads(line) for line in output.splitlines() if line.startswith('{')]
 assert [v['status'] for v in replies]==['QUERY','NOT_ALLOWED','QUERY','CONFIGURED','CONFIGURED','INVALID_REQUEST','INVALID_REQUEST','INVALID_REQUEST','NOT_ALLOWED']
 assert replies[0]['output_enabled']==bool(gate)
 assert replies[0]['max_speed']==300 and replies[0]['T']==240
 print(output.splitlines()[-1])
