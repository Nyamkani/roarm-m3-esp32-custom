#!/usr/bin/env python3
"""Host-only: real T102 parser, MOVE adapter, settlement and T234 JSON; no hardware.
Artifacts stay in this worktree's build/host-move. Run after IDF configure.
"""
from pathlib import Path
import subprocess, sys, re, json, os
sys.dont_write_bytecode=True
from parking_sequence_check import block
root=Path(__file__).resolve().parents[1]
d=Path(os.environ.get('ROARM_HOST_MOVE_BUILD', str(root/'build/host-move'))); d.mkdir(parents=True,exist_ok=True)
s=(root/'main/motor_interface.cpp').read_text()
main=(root/'main/main.cpp').read_text()
adapter=s[s.index('bool MotorInterface::SetPositionMoveSpeed('):s.index('bool MotorInterface::GetFeedbackFrame(')]
completion=block(s[s.index('void MotorInterface::CommComplete()'):],'if (state_ == MotorInterfaceState::ARMED && move_active_)')
evaluate=block(s,'bool MotorInterface::EvaluatePositionSettlement(')
failure=block(s,'void MotorInterface::HandleCommunicationFailure()')
transition=block(s,'void MotorInterface::ChangeState(')
transition=transition[:transition.index('    const bool tracking_exit')]+'    state_=next;\n}'
sync=block(s,'void MotorInterface::CommSyncWrite()')
assert 'STOP_REQUESTED' in sync and 'UNKNOWN' in sync

assert s.index('if (!ValidateFeedback(cycle_feedback_, now_us))',s.index('void MotorInterface::CommProcess()')) < s.index('!ProcessPositionMove(now_us)')
assert 'move_epoch_.fetch_add(1)' in block(s,'void MotorInterface::ChangeState(')
assert 'initialization_complete_.store(boot_scan_verified_.load()' in s
assert 'calibration_valid_.store(true)' not in s
(d/'esp_timer.h').write_text('#pragma once\n#include <cstdint>\nint64_t esp_timer_get_time();\n')
(d/'motor_interface.h').write_text(r"""
#pragma once
#include "position_move.h"
#include "position_stop.h"
#include "position_settlement.h"
#include "park_stall_compensation.h"
#include "joint_mapper.h"
#include <atomic>
#include <functional>
#include <string>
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
enum class MotorCommState{IDLE,COMPLETE};
using esp_err_t=int;
constexpr int ESP_OK=0,ESP_FAIL=-1;
namespace tracking {enum class Reason{TX_FAILED};}
struct MotorFeedback{};
struct MotorInterface {
 park_stall::Compensation park_stall_;
 unsigned park_stage_=0;
 MotorInterfaceState state_=MotorInterfaceState::ARMED;
 std::atomic<bool> session_full_home_{false},initialization_complete_{false};
 std::atomic<uint32_t> application_feedback_ms_{0};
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
 MotorCommandFrame hold_command_,cycle_command_,move_stop_goal_;
 position_move::DecelerationLimiter move_stop_;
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
 void EnterError(){AbortPositionMove(std::string(move_reason_.load())=="NONE" ? "SERVO_ERROR" : move_reason_.load());move_status_=position_move::Status::UNKNOWN;++errors;state_=MotorInterfaceState::ERROR;move_active_=false;move_finished_=false;move_epoch_++;}
 void ResetPositionSettlement(){position_settlement_.Reset();}
 void RequestServoOff(){++offs;servo_request_=ServoRequest::OFF;}
 void RequestServoOn(){}
 void RequestServoPark(){servo_request_=ServoRequest::PARK;}
 bool RequestHomeHoldAbort(){return false;}
 bool SetJointTargets(const JointAngles&){return false;}
 bool GetJointFeedback(JointAngles&){return false;}
 bool RequestPositionMove(const JointAngles&);
 bool RequestPositionMoveStop();
 void AbortPositionMove(const char*);
 bool output_inhibit_=false;
 unsigned current_motor_index_=0;
 struct FakeServo{void SetFeedback(const MotorFeedback&) {}} motors_[7];
 SharedSnapshot<MotorFeedbackFrame> feedback_snapshot_;
 void ChangeControlValidity(bool){}
 void ResetReceive(){}
 void ChangeCommState(MotorCommState){}
 int tx_count=0,tx_result=ESP_OK;
 int64_t comm_cycle_start_us_=clock_us;
 static constexpr int64_t CYCLE_BUDGET_US=10000;
 bool park_stop_pending_=false,home_stop_pending_=false,command_valid_=true;
 tracking::Reason tracking_reason_{};
 int SendSyncPosition(const MotorCommandFrame&){++tx_count;return tx_result;}
 void CommSyncWrite() SYNC
 void CaptureErrorContext(const char*){}
 struct {bool valid=false;} pending_error_;
 void RecordCommunicationError(){}
 void HandleCommunicationFailure() FAILURE
 void ChangeState(MotorInterfaceState next) TRANSITION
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
""".replace('EVALUATE',evaluate).replace('COMPLETION',completion).replace('FAILURE',failure).replace('TRANSITION',transition).replace('SYNC',sync))
for file in ('arm_command_interface.cpp','arm_command_interface.h'):
 (d/file).write_text((root/'main'/file).read_text())
handler=main[main.index('    // T241:'):main.index('    // T242:')]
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


void deceleration_tests(){
 using namespace position_move;
 int max_pair=0,max_step=0;
 for(int speed:{10,100,300}) for(int offset:{-1,0,1}) for(int sign:{-1,1}) for(int timing:{0,1,2}) {
  Goals start{2047,2000,int16_t(2094+offset),2047,2047,2047,2047},goal=start;
  goal[0]+=sign*500;goal[1]+=sign*400;goal[2]=4094-goal[1];goal[3]+=sign*300;
  Limiter move;assert(move.Begin(start,goal,speed,0,StartSource::COMMANDED_RETARGET));assert(move.Advance(10000));
  DecelerationLimiter stop;assert(stop.Begin(move,move.Current(),10000));
  auto first=move.Current(),old=first;
  assert(stop.Current()==first);assert(std::abs(stop.Velocity()-speed)<1e-9);
  assert(std::abs(stop.PlannedDistance()-speed*speed/600.0)<1e-9);
  int64_t now=10000;
  for(int n=0;n<400 && !stop.Finished();++n){
   int dt=timing==0?10000:timing==1?(n%3==0?5000:n%3==1?10000:17000):2000000;
   now+=dt;auto v=stop.Velocity();assert(stop.Advance(now));
   assert(stop.Velocity()<=v && stop.Velocity()<=speed);
   assert(std::abs(stop.Velocity()-std::max(0.0,v-300.0*dt/1000000.0))<1e-9);
   auto q=stop.Current();int pair=std::abs(q[1]+q[2]-4094);max_pair=std::max(max_pair,pair);assert(pair<=1);
   for(unsigned i=0;i<7;++i){int step=q[i]-old[i];max_step=std::max(max_step,std::abs(step));assert(std::abs(step)<=5);
    assert(int64_t(step)*(goal[i]-start[i])>=0);
   }
   old=q;
  }
  assert(stop.Finished());
  if(timing!=2) {
   const double expected_distance=speed*speed/600.0;
   for(unsigned i=0;i<7;++i)
    assert(std::abs(double(old[i]-first[i])-double(goal[i]-start[i])/500.0*expected_distance)<1.000001);
  }
  assert(stop.Advance(now+1000000));assert(stop.Current()==old);
  assert(!stop.Advance(now-1));
 }
 Goals a{2047,2047,2047,2047,2047,2047,2047},b=a;b[0]+=500;
 Limiter move;DecelerationLimiter stop;assert(move.Begin(a,b,300,0));
 assert(!stop.Begin(move,move.Current(),0)); // No rate history.
 assert(std::strcmp(stop.Error(),"STOP_RATE_UNAVAILABLE")==0);
 assert(move.Advance(10000));assert(!stop.Begin(move,move.Current(),-1));
 a[0]=4090;b=a;b[0]=4095;assert(move.Begin(a,b,300,0));assert(move.Advance(10000));
 assert(!stop.Begin(move,move.Current(),10000)); // Remaining range < braking distance.
 assert(std::strcmp(stop.Error(),"STOP_INSUFFICIENT_RANGE")==0);
 a[0]=2047;b=a;b[0]+=2;assert(move.Begin(a,b,300,0));assert(move.Advance(10000));
 assert(stop.Begin(move,move.Current(),10000));assert(std::abs(stop.Velocity()-200.0)<1e-9);
 assert(move.Advance(20000));assert(stop.Begin(move,move.Current(),20000));assert(stop.Finished());
 std::cout<<"PASS deceleration 10/100/300, fixed/irregular/delayed, max coupling="<<max_pair<<", max increment="<<max_step<<"\n";
}
void stop_tests(){
 using S=position_move::Status;
#if MOTOR_POSITION_MOVE_OUTPUT_ENABLE && MOTOR_POSITION_STOP_OUTPUT_ENABLE
 using R=ArmCommandInterface::CommandResult;
 auto prime=[](MotorInterface& m){
  ArmCommandInterface p(m);assert(p.HandleJsonCommand(target)==R::ACCEPTED);assert(m.ProcessPositionMove(clock_us));
  clock_us+=10000;assert(m.ProcessPositionMove(clock_us));m.FeedbackTick();m.comm_cycle_start_us_=clock_us;
 };
 for(int speed:{10,100,300}) {
  MotorInterface m;m.move_speed_=speed;ArmCommandInterface p(m);prime(m);
  auto initial=m.hold_command_;auto epoch=m.move_epoch_.load();
  assert(m.RequestPositionMoveStop());assert(!m.RequestPositionMoveStop());
  assert(p.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);
  m.CommSyncWrite();assert(m.tx_count==0);
  assert(m.ProcessPositionMove(clock_us));assert(m.GetPositionMoveStatus()==S::STOPPING && m.move_epoch_>epoch);
  for(unsigned i=0;i<7;++i)assert(m.hold_command_.motors[i].target_position==initial.motors[i].target_position);
  m.CommSyncWrite();assert(m.tx_count==1);m.Complete();assert(m.GetPositionMoveStatus()==S::STOPPING);
  int n=0;
  while(m.GetPositionMoveStatus()==S::STOPPING && ++n<200){
   clock_us+=n%3==0?5000:n%3==1?10000:17000;m.FeedbackTick();
   auto old=m.hold_command_;assert(m.ProcessPositionMove(clock_us));
   assert(p.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);assert(!m.RequestPositionMoveStop());
   for(unsigned i=0;i<7;++i)assert(std::abs(m.hold_command_.motors[i].target_position-old.motors[i].target_position)<=5);
   assert(std::abs(m.hold_command_.motors[1].target_position+m.hold_command_.motors[2].target_position-4094)<=1);
   m.FeedbackTick();m.Complete();
  }
  assert(m.GetPositionMoveStatus()==S::SETTLING);
  assert(p.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);
  auto held=m.hold_command_;clock_us+=10000;m.FeedbackTick();m.Complete();
  for(int k=0;k<25;++k){clock_us+=10000;m.Complete();}
  assert(m.GetPositionMoveStatus()==S::SETTLING); // Repeated old feedback cannot finish.
  for(int k=0;k<30;++k){clock_us+=10000;m.FeedbackTick();assert(m.ProcessPositionMove(clock_us));m.Complete();}
  assert(m.GetPositionMoveStatus()==S::STOPPED_HOLD && !m.move_active_ && m.offs==0);
  assert(p.HandleJsonCommand(target)==R::ACCEPTED);assert(m.ProcessPositionMove(clock_us));
  assert(m.GetPositionMoveStatus()==S::STOPPED_HOLD && m.GetPositionMoveRequestStatus()==S::REJECTED);
  for(unsigned i=0;i<7;++i)assert(m.hold_command_.motors[i].target_position==held.motors[i].target_position);
  m.ChangeState(speed==10?MotorInterfaceState::PARKING:speed==100?MotorInterfaceState::HOMING:MotorInterfaceState::DISARMING);
  assert(m.GetPositionMoveStatus()==S::INTERRUPTED);m.ChangeState(MotorInterfaceState::ARMED);
  assert(m.GetPositionMoveStatus()!=S::STOPPED_HOLD);
 }
 for(int fault=0;fault<8;++fault){
  MotorInterface m;ArmCommandInterface p(m);prime(m);assert(m.RequestPositionMoveStop());
  if(fault==0)m.cycle_feedback_.motors[0].timestamp_us=clock_us-30001;
  if(fault==1)m.cycle_feedback_.motors[0].valid=false;
  if(fault==2)m.cycle_feedback_.motors[0].position+=161;
  if(fault==3)m.cycle_feedback_.motors[2].position+=33;
  if(fault==4)m.cycle_feedback_.motors[1].position=1022;
  if(fault<5)assert(!m.ProcessPositionMove(clock_us));
  else {
   assert(m.ProcessPositionMove(clock_us));
   if(fault==5){clock_us=m.move_deadline_us_+1;assert(!m.ProcessPositionMove(clock_us));}
   if(fault==6)m.HandleCommunicationFailure();
   if(fault==7){m.tx_result=ESP_FAIL;m.CommSyncWrite();}
  }
  assert(m.GetPositionMoveStatus()==S::UNKNOWN && !m.move_active_ && m.offs==0);
  assert(p.HandleJsonCommand(target)==R::MOTOR_UNAVAILABLE);
  m.output_inhibit_=false;auto tx=m.tx_count;m.CommSyncWrite();assert(m.tx_count==tx);
 }
 MotorInterface unknown;ArmCommandInterface pu(unknown);
 assert(pu.HandleJsonCommand(target)==R::ACCEPTED);assert(unknown.ProcessPositionMove(clock_us));
 assert(unknown.RequestPositionMoveStop());assert(!unknown.ProcessPositionMove(clock_us));
 assert(unknown.GetPositionMoveStatus()==S::UNKNOWN); // Missing velocity history.

 // Production handling of preflight range failure and errors after deceleration starts.
 for(int fault=0;fault<4;++fault) {
  MotorInterface m;prime(m);
  if(fault==0) {
   position_move::Goals a{4090,2047,2047,2047,2047,2047,2047},b=a;b[0]=4095;
   assert(m.move_trajectory_.Begin(a,b,300,clock_us-10000));assert(m.move_trajectory_.Advance(clock_us));
   for(unsigned i=0;i<7;++i)m.hold_command_.motors[i].target_position=m.move_trajectory_.Current()[i];
   m.FeedbackTick();
  }
  assert(m.RequestPositionMoveStop());
  if(fault==0) assert(!m.ProcessPositionMove(clock_us));
  else {
   assert(m.ProcessPositionMove(clock_us));
   if(fault==1)m.cycle_feedback_.motors[0].position+=161;
   if(fault==2)m.cycle_feedback_.motors[2].position+=33;
   if(fault==3)clock_us-=1;
   assert(!m.ProcessPositionMove(clock_us));
  }
  assert(m.GetPositionMoveStatus()==S::UNKNOWN && m.offs==0 && m.tx_count==0);
  if(fault==0)assert(std::strcmp(m.GetPositionMoveReason(),"STOP_INSUFFICIENT_RANGE")==0);
  if(fault==3)assert(std::strcmp(m.GetPositionMoveReason(),"STOP_CLOCK_ERROR")==0);
 }
 MotorInterface race;ArmCommandInterface pr(race);prime(race);
 after_publish=[&](){assert(race.RequestPositionMoveStop());};
 assert(pr.HandleJsonCommand(target)==R::ACCEPTED);after_publish={};
 assert(race.ProcessPositionMove(clock_us));assert(race.GetPositionMoveStatus()==S::STOPPING);
 for(auto request:{ServoRequest::OFF,ServoRequest::PARK,ServoRequest::HOME}) for(int order:{0,1,2}) {
  MotorInterface m;ArmCommandInterface p(m);prime(m);
  if(order==0){m.servo_request_=request;assert(!m.RequestPositionMoveStop());}
  else {assert(m.RequestPositionMoveStop());if(order==2)assert(m.ProcessPositionMove(clock_us));m.servo_request_=request;}
  auto held=m.hold_command_;assert(m.ProcessPositionMove(clock_us));
  for(unsigned i=0;i<7;++i)assert(held.motors[i].target_position==m.hold_command_.motors[i].target_position);
  m.ChangeState(request==ServoRequest::PARK?MotorInterfaceState::PARKING:request==ServoRequest::HOME?MotorInterfaceState::HOMING:MotorInterfaceState::DISARMING);
  assert(m.GetPositionMoveStatus()==S::INTERRUPTED && !m.move_active_);
 }
 MotorInterface off;ArmCommandInterface poff(off);prime(off);
 assert(off.RequestPositionMoveStop());assert(off.ProcessPositionMove(clock_us));
 poff.HandleJsonCommand(R"({"T":0})");assert(off.servo_request_==ServoRequest::OFF);
 off.CommSyncWrite();assert(off.tx_count==0);
 std::cout<<"PASS production deceleration STOP/SETTLING, invalid feedback/TX/timeout, no replay, control priority and post-stop state transitions\n";
#else
 MotorInterface x;x.move_status_=S::RUNNING;assert(!x.RequestPositionMoveStop());
#endif
}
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

void retarget_tests(){
 using namespace position_move;
 constexpr auto source=StartSource::COMMANDED_RETARGET;
 int max_error=0,max_step=0;
 for(int speed:{10,100,300}) for(int offset:{-1,0,1}) {
  Goals a{2047,2000,int16_t(2094+offset),2047,2047,2047,2047};
  // Small, reversed, stationary shoulder, same target, one-sided rounding.
  for(int change:{-10,-1,0,1,10}) {
   auto b=a;b[1]+=change;b[2]=4094-b[1];b[0]+=20;
   Limiter l;assert(l.Begin(a,b,speed,0,source));assert(l.Current()==a);
   auto prev=a;
   for(int64_t now=10000;now<=4000000;now+=10000){
    assert(l.Advance(now));auto q=l.Current();
    max_error=std::max(max_error,std::abs(q[1]+q[2]-4094));
    assert(std::abs(q[1]+q[2]-4094)<=1);
    for(unsigned i=0;i<7;++i){int step=std::abs(q[i]-prev[i]);max_step=std::max(max_step,step);assert(step<=5);}
    prev=q;
   }
   assert(l.Current()==b);
  }
  // Repeated reversal before completion. All seven axes share one progress.
  Limiter l;auto current=a;int64_t now=0;Goals goal=a;
  for(int n=0;n<150;++n){
   goal=current;goal[1]+=(n%2? -7:9);goal[2]=4094-goal[1];goal[0]+=(n%2?-20:20);
   assert(l.Begin(current,goal,speed,now,source));assert(l.Current()==current);
   auto start=current;
   int distance=0;for(unsigned i=0;i<7;++i)distance=std::max(distance,std::abs(goal[i]-start[i]));
   int64_t progress=0;
   for(int dt:{5000,10000,17000,500000}) {
    now+=dt;progress=std::min<int64_t>(distance*1000000LL,progress+std::min<int64_t>(speed*int64_t(dt),5000000));
    assert(l.Advance(now));auto q=l.Current();
    assert(std::abs(q[1]+q[2]-4094)<=1);
    max_error=std::max(max_error,std::abs(q[1]+q[2]-4094));
    for(unsigned i=0;i<7;++i){
     assert(q[i]==start[i]+int64_t(goal[i]-start[i])*progress/(distance*1000000LL));
     int step=std::abs(q[i]-current[i]);max_step=std::max(max_step,step);assert(step<=5);
    }
    current=q;
   }
  }
  for(int i=0;i<300;++i){now+=10000;assert(l.Advance(now));auto q=l.Current();
   assert(std::abs(q[1]+q[2]-4094)<=1);
   for(unsigned j=0;j<7;++j)assert(std::abs(q[j]-current[j])<=5);
   current=q;
  }
  assert(current==goal);assert(current[1]+current[2]==4094);
  assert(l.Begin(current,current,speed,now,source));assert(l.Advance(now+10000));assert(l.Current()==current);
 }
 Goals a{2047,2000,2093,2047,2047,2047,2047},b=a;b[1]=2010;b[2]=2084;
 Limiter l;assert(!l.Begin(a,b,100,0)); // Initial measured start stays strict.
 assert(l.Begin(a,b,100,0,source));
 a[2]=2096;assert(!l.Begin(a,b,100,0,source)); // Not quantization.
 b[2]++;assert(!l.Begin(a,b,100,0,source));
 a[1]=1022;assert(!l.Begin(a,b,100,0,source));
 std::cout<<"PASS retarget speeds=10/100/300, 1350 replacements, max coupling error="<<max_error
          <<", max per-servo increment="<<max_step<<"\n";
}
int main(){
 { MotorInterface park; park.state_=MotorInterfaceState::PARKING; park.park_stage_=1;
   park.park_stall_.Transmitted(3039,true,1);
   for(int n=1;n<=51;++n)park.park_stall_.Update(3039,3039,3055,0,n*10000,n*10000,true,true);
   assert(park.park_stall_.Active());
   park.HandleCommunicationFailure();
   assert(park.state_==MotorInterfaceState::ERROR && park.output_inhibit_);
 }

 trajectory_tests();retarget_tests();deceleration_tests();stop_tests();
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


 // Measured shoulder residual with Base-only request: real adapter retains first HOLD.
 {
  MotorInterface m;
  position_move::Goals start{2047,1695,2397,2047,2047,2047,2047};
  ServoPositions requested{};requested.counts=start;
  requested.counts[0]=3071;requested.counts[2]=2399;
  for(unsigned i=0;i<7;++i){m.hold_command_.motors[i].target_position=start[i];
   m.cycle_feedback_.motors[i].position=start[i];m.cycle_feedback_.motors[i].timestamp_us=clock_us;}
  JointAngles target{};assert(JointMapper::ToJointAngles(requested,target));
  assert(m.RequestPositionMove(target));
  assert(m.ProcessPositionMove(clock_us));
  assert(m.GetPositionMoveRequestStatus()==position_move::Status::ACCEPTED);
  for(unsigned i=0;i<7;++i)assert(m.hold_command_.motors[i].target_position==start[i]);
  for(int n=0;n<500;++n){clock_us+=10000;auto old=m.hold_command_;
   assert(m.ProcessPositionMove(clock_us));
   for(unsigned i=0;i<7;++i)assert(std::abs(m.hold_command_.motors[i].target_position-old.motors[i].target_position)<=5);
   assert(std::abs(m.hold_command_.motors[1].target_position+m.hold_command_.motors[2].target_position-4094)<=2);
   m.FeedbackTick();m.Complete();
  }
  assert(m.GetPositionMoveStatus()==position_move::Status::SETTLED);
 }
 // Start from a previously generated command, not a feedback recapture.
 // Larger measured initial offset still has the original admission policy.
 for(int offset:{-1,1,2}) {
  MotorInterface rt;ArmCommandInterface rp(rt);
  position_move::Goals start{2047,2000,int16_t(2094+offset),2047,2047,2047,2047};
  auto original=start;original[1]=2200;original[2]=1894;
  assert(rt.move_trajectory_.Begin(start,original,100,clock_us));
  rt.move_active_=true;rt.move_deadline_us_=clock_us+10000000;
  rt.move_status_=position_move::Status::RUNNING;
  for(unsigned i=0;i<7;++i){rt.hold_command_.motors[i].target_position=start[i];rt.cycle_feedback_.motors[i].position=start[i];}
  ServoPositions requested{};requested.counts=start;requested.counts[1]=2010;requested.counts[2]=2084;
  JointAngles joints{};assert(JointMapper::ToJointAngles(requested,joints));
  char json[512];std::snprintf(json,sizeof(json),
   R"({"T":102,"base":%.9g,"shoulder":%.9g,"elbow":%.9g,"wrist":%.9g,"roll":%.9g,"hand":%.9g})",
   double(joints.base),double(joints.shoulder),double(joints.elbow),double(joints.wrist),double(joints.roll),double(joints.gripper));
  assert(rp.HandleJsonCommand(json)==R::ACCEPTED);
  assert(rt.ProcessPositionMove(clock_us));assert(rt.move_active_ && rt.errors==0);
  if(offset==2){
   assert(rt.GetPositionMoveRequestStatus()==position_move::Status::REJECTED);
   assert(rt.move_trajectory_.Goal()==original);
   clock_us+=20000;assert(rt.ProcessPositionMove(clock_us));
   assert(rt.hold_command_.motors[1].target_position>start[1]);
  }else{
   assert(rt.GetPositionMoveRequestStatus()==position_move::Status::ACCEPTED);
   for(unsigned i=0;i<7;++i)assert(rt.hold_command_.motors[i].target_position==start[i]);
   for(int i=0;i<150;++i){clock_us+=10000;auto old=rt.hold_command_;assert(rt.ProcessPositionMove(clock_us));
    assert(std::abs(rt.hold_command_.motors[1].target_position+rt.hold_command_.motors[2].target_position-4094)<=1);
    for(unsigned j=0;j<7;++j)assert(std::abs(rt.hold_command_.motors[j].target_position-old.motors[j].target_position)<=5);
    rt.FeedbackTick();rt.Complete();
   }
   assert(rt.GetPositionMoveStatus()==position_move::Status::SETTLED);
  }
 }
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
 SpeedJson(R"({"T":241})");
 SpeedJson(R"({"T":241,"cmd":true})");
 SpeedJson(R"({"T":241,"cmd":1,"cmd":1})");
 SpeedJson(R"({"T":241,"cmd":1,"extra":0})");
 SpeedJson(R"({"T":241,"cmd":1})");
#if MOTOR_POSITION_MOVE_OUTPUT_ENABLE && MOTOR_POSITION_STOP_OUTPUT_ENABLE
 ArmCommandInterface stop_json(motor_interface);
 assert(stop_json.HandleJsonCommand(target)==R::ACCEPTED);
 assert(motor_interface.ProcessPositionMove(clock_us));
 SpeedJson(R"({"T":241,"cmd":1})");
 SpeedJson(R"({"T":241,"cmd":1})");
 assert(motor_interface.GetPositionMoveStatus()==position_move::Status::STOP_REQUESTED);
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
for gate,stop_gate in ((0,0),(1,0),(1,1)):
 exe=d/f'test-{gate}-{stop_gate}'
 subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',f'-DMOTOR_POSITION_MOVE_OUTPUT_ENABLE={gate}',f'-DMOTOR_POSITION_STOP_OUTPUT_ENABLE={stop_gate}',
   '-I',str(d),'-I',str(root/'main'),'-I',str(cjson),str(d/'test.cpp'),str(d/'arm_command_interface.cpp'),
   str(root/'main/joint_mapper.cpp'),str(root/'main/arm_kinematics.cpp'),str(d/'cJSON.o'),'-o',str(exe)],check=True)
 output=subprocess.check_output([str(exe)],text=True)
 replies=[json.loads(line) for line in output.splitlines() if line.startswith('{')]
 stops=[v for v in replies if v['T']==241]
 assert [v['status'] for v in stops]==['QUERY','INVALID_REQUEST','INVALID_REQUEST','INVALID_REQUEST','NOT_ALLOWED']+(['ACCEPTED','NOT_ALLOWED'] if gate and stop_gate else [])
 assert stops[0]['output_enabled']==bool(stop_gate)
 replies=[v for v in replies if v['T']!=241]
 assert [v['status'] for v in replies]==['QUERY','NOT_ALLOWED','QUERY','CONFIGURED','CONFIGURED','INVALID_REQUEST','INVALID_REQUEST','INVALID_REQUEST','NOT_ALLOWED']
 assert replies[0]['output_enabled']==bool(gate)
 assert replies[0]['max_speed']==300 and replies[0]['T']==240
 print("\n".join(line for line in output.splitlines() if line.startswith("PASS")))
