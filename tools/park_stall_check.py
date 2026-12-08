#!/usr/bin/env python3
"""Host C++ controller plus extracted PARK FSM/ramp/Observer/packet construction.
No device access; mocked TX success and injected feedback, not physical validation.
"""
from pathlib import Path
import sys, subprocess, tempfile
sys.dont_write_bytecode=True
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tools'))
from parking_sequence_check import block
unit=r"""
#include "park_stall_compensation.h"
#include <cassert>
#include <iostream>
#include <string>
using namespace park_stall;
constexpr int GOAL=3039; // Independent test target, not the production PARK target
Event sample(Compensation& c,int p,int64_t t,int v=0,bool valid=true,bool safe=true){
 return c.Update(GOAL,c.Goal(GOAL),p,v,t,t,valid,safe);
}
void trigger(Compensation& c,int p){
 c.Transmitted(GOAL,true,1000);
 for(int i=0;i<50;++i)assert(sample(c,p,10000+i*10000)==Event::NONE);
 assert(sample(c,p,510000)==Event::BOOST);
}
int main(){
 // Stall speed excursion discards the previous 490 ms observation.
 {Compensation c;c.Transmitted(GOAL,true,1);
  for(int i=1;i<=50;++i)assert(sample(c,3055,i*10000)==Event::NONE);
  assert(sample(c,3055,510000,51)==Event::NONE);
  for(int i=52;i<102;++i)assert(sample(c,3055,i*10000)==Event::NONE);
  assert(sample(c,3055,1020000)==Event::BOOST);
  assert(c.Used() && c.PhaseElapsedUs(1020000)==0);
 }
 // Measured sequence: policy inputs, NOT validated safe speed limits.
 {Compensation c;c.Transmitted(3055,true,1);
  for(int i=1;i<=51;++i)c.Update(3055,3055,3070,0,i*10000,i*10000,true,true);
  assert(c.Used() && c.BoostGoal()==3050);
  c.Transmitted(3050,true,515000);
  assert(c.Update(3055,3050,3069,-100,520000,520000,true,true)==Event::NONE);
  assert(c.Update(3055,3050,3067,-100,530000,530000,true,true)==Event::NONE);
  assert(c.Update(3055,3050,3066,-500,540000,540000,true,true)==Event::NONE);
  assert(c.Update(3055,3050,3065,-100,550000,550000,true,true)==Event::RESTORE);
  assert(c.Goal(3055)==3055 && c.PhaseElapsedUs(560000)==10000);
 }
 // In-range feedback cannot restore without a boost TX, or at its timestamp.
 {Compensation c;trigger(c,3055);
  assert(sample(c,3048,520000,-100)==Event::NONE);
  c.Transmitted(3034,true,530000);
  assert(sample(c,3048,530000,-100)==Event::NONE);
  assert(sample(c,3048,540000,-100)==Event::RESTORE);
 }
 // Real common Observer: original TX proof, new frames, speed reset, duplicates.
 {position_settlement::Observer o;
  std::array<position_settlement::Sample,7> s{};
  auto observe=[&](int64_t stamp,int v){s[3]={3055,3055,3055,v,stamp,true};return o.Observe(s,8,stamp,30000);};
  o.Transmitted(3,3050,true,1);o.Reset();
  assert(!observe(10000,0)); // No original TX after Reset.
  o.Transmitted(3,3055,true,20000);
  assert(!observe(20000,0)); // Same timestamp is not post-TX feedback.
  assert(!observe(30000,0));
  for(int64_t t=40000;t<=220000;t+=10000)assert(!observe(t,0));
  assert(!observe(230000,100)); // Would have been 200ms; speed resets it.
  assert(!observe(240000,0));
  for(int n=0;n<100;++n)assert(!observe(240000,0));
  for(int64_t t=250000;t<440000;t+=10000)assert(!observe(t,0));
  assert(observe(440000,0));
 }
 // All remaining protection categories stay fatal after compensation begins.
 for(int which=0;which<3;++which){Compensation c;trigger(c,3055);c.Transmitted(3034,true,515000);
  const int p=which==0?4096:(which==1?3200:3058);
  assert(sample(c,p,520000)==Event::FAILED);
  assert(c.Used() && c.PhaseElapsedUs(520000)==10000);
  if(which==2)assert(std::string(c.Reason())=="POSITION_ERROR_WORSENED");
 }
 for(int p:{3055,3023}) {
  Compensation c;trigger(c,p);assert(c.Goal(GOAL)==(p>GOAL?3034:3044));
  c.Transmitted(c.Goal(GOAL),true,515000);
  assert(sample(c,p>GOAL?3048:3030,520000)==Event::RESTORE);
  assert(c.Goal(GOAL)==GOAL);
  c.Transmitted(GOAL,true,525000);
  for(int i=0;i<200;++i)assert(sample(c,GOAL,530000+i*10000)==Event::NONE);
  assert(c.Goal(GOAL)==GOAL); // one shot, no offset accumulation
 }
 for(int p:{3039,3029,3049}) {Compensation c;c.Transmitted(GOAL,true,1);
  for(int i=1;i<200;++i)assert(sample(c,p,i*10000)==Event::NONE);
  assert(!c.Active());}
 {Compensation c;trigger(c,3055);c.Transmitted(3034,true,515000);
  assert(sample(c,3055,1510000)==Event::FAILED);assert(c.Goal(GOAL)==3034);}
 {Compensation c;trigger(c,3055);assert(sample(c,3058,520000)==Event::FAILED);}
 {Compensation c;trigger(c,3055);c.Transmitted(3034,true,515000);
  assert(sample(c,3050,520000)==Event::NONE);
  assert(sample(c,3054,530000)==Event::FAILED);} // worsening after partial improvement
 for(int fault=0;fault<5;++fault){Compensation c;trigger(c,3055);c.Transmitted(3034,true,515000);
  if(fault==0)assert(sample(c,3055,520000,51)==Event::NONE); // Moving, not settling
  if(fault==1)assert(sample(c,3055,520000,0,false)==Event::FAILED);
  if(fault==2){c.Transmitted(3034,false,516000);assert(sample(c,3055,520000)==Event::FAILED);}
  if(fault==3)assert(c.Update(GOAL,3034,3055,0,520000,550001,true,true)==Event::FAILED);
  if(fault==4)assert(sample(c,3055,520000,0,true,false)==Event::FAILED);
 }
 for(int fault=0;fault<7;++fault){Compensation c;c.Transmitted(GOAL,true,1);
  for(int i=1;i<100;++i){auto t=i*10000;
   auto e=c.Update(GOAL,fault==0?3040:GOAL,fault==1?4096:3055,fault==2?51:0,
       fault==3?1:t,t,fault!=4,fault!=5);
   if(fault==6){c.Transmitted(GOAL,false,t);}
   assert(e!=Event::BOOST);
  }assert(!c.Active());}
 {Compensation c;c.Transmitted(GOAL,true,1);
  for(int i=1;i<100;++i)assert(sample(c,i%2?3055:3058,i*10000)==Event::NONE);
  for(int i=0;i<100;++i)assert(sample(c,3055,1000000)==Event::NONE);
  assert(!c.Active());}
 {Compensation c;trigger(c,3055);c.Transmitted(3034,true,515000);
  assert(sample(c,3048,520000)==Event::RESTORE);c.Transmitted(GOAL,true,525000);
  assert(sample(c,3055,1520000)==Event::FAILED);}
 // Arbitrary targets: signed +/-5, one attempt, return to the same target.
 for(int target : {20,1000,2047,3055,4075}) for(int side : {-1,1}) {
  Compensation c;c.Transmitted(target,true,1);
  for(int i=1;i<=51;++i){
   auto e=c.Update(target,target,target+side*16,0,i*10000,i*10000,true,true);
   assert(e==(i==51 ? Event::BOOST : Event::NONE));
  }
  assert(c.Goal(target)==target-side*OFFSET);
  c.Transmitted(c.Goal(target),true,515000);
  assert(c.Update(target,c.Goal(target),target,0,520000,520000,true,true)==Event::RESTORE);
  assert(c.Goal(target)==target);
  c.Transmitted(target,true,525000);
  for(int i=0;i<50;++i)assert(c.Update(target,target,target,0,530000+i*10000,530000+i*10000,true,true)==Event::NONE);
  assert(c.Update(target+1,target,target,0,1040000,1040000,true,true)==Event::FAILED);
 }
 for(int target:{2,4093}) {
  Compensation c;c.Transmitted(target,true,1);Event e=Event::NONE;
  for(int i=1;i<=51;++i)e=c.Update(target,target,target==2?18:4077,0,i*10000,i*10000,true,true);
  assert(e==Event::FAILED); // offset would cross physical encoder range
 }
 std::cout<<"PASS stall controller: fresh 500ms, +/-5 once, restore, timeouts, worsening, invalid/TX/stale/velocity/corridor, no accumulation\n";
}
"""
# Fixture uses real StateParking, movement loop, settlement wrapper and SYNC_WRITE packing.
ns={'__file__':str(root/'tools/park_stage_gate_check.py')}
fixture=(root/'tools/park_stage_gate_check.py').read_text().split("code+=r"+chr(39)*3)[0]
exec(compile(fixture,'park_fixture','exec'),ns)
code=ns['code'];source=ns['s']
helper=block(source,'bool MotorInterface::UpdateParkStallCompensation(')
code=code.replace('#include "park_stall_compensation.h"','#include "park_stall_compensation.h"\n#include "home_safety_config.h"')
code=code.replace(' void StateParking()', ' bool UpdateParkStallCompensation(int64_t now_us)'+helper+'\n void StateParking()')
code+=r"""
void Tick(MotorInterface& m){
 clock_us+=10000;m.now_us=clock_us;
 for(auto& f:m.cycle_feedback_.motors)f.timestamp_us=clock_us;
 m.Track();if(m.error)return;
 if(!m.UpdateParkStallCompensation(clock_us))return;
 auto before=m.park_command_.motors[3].target_position;
 m.Move();assert(m.Packet()==7);
 assert(std::abs(m.sent[3]-before)<=5);
 m.park_stall_.Transmitted(m.sent[3],true,clock_us);
 m.Complete();m.StateParking();
}
MotorInterface fixture(int p){
 MotorInterface m;m.park_phase_=MotorInterface::ParkPhase::MOVE;
 m.park_command_initialized_=true;m.park_stage_=1;m.park_seed_pending_=false;
 for(int i=0;i<7;++i){m.park_command_.motors[i].target_position=m.PARK_GOALS[i];
  m.cycle_feedback_.motors[i].position=m.PARK_GOALS[i];}
 m.park_command_.motors[3].target_position=3055;m.cycle_feedback_.motors[3].position=p;
 return m;
}
int main(){
#if MOTOR_CONTROL_MODE != MOTOR_CONTROL_POSITION
 auto m=fixture(3071);assert(m.UpdateParkStallCompensation(1000000));assert(!m.park_stall_.Active());
#elif !MOTOR_PARK_STALL_COMPENSATION_RANGE_VERIFIED
 auto m=fixture(3071);for(int n=0;n<100;++n){Tick(m);assert(m.sent[3]==3055);}
 assert(!m.park_stall_.Active());
#else
 clock_us=1000;auto measured=fixture(3070);
 for(int n=0;n<52;++n)Tick(measured);
 assert(measured.sent[3]==3050);
 for(int p:{3069,3067}) {measured.cycle_feedback_.motors[3].position=p;
  measured.cycle_feedback_.motors[3].velocity=-100;Tick(measured);
  assert(!measured.error && measured.park_stage_==1);}
 measured.cycle_feedback_.motors[3].position=3055;
 Tick(measured);assert(measured.sent[3]==3055 && !measured.position_settled_);
 for(int n=0;n<25;++n){Tick(measured);assert(!measured.error && measured.park_stage_==1);}
 measured.cycle_feedback_.motors[3].velocity=0;
 Tick(measured);
 for(int n=0;n<19;++n){Tick(measured);assert(measured.park_stage_==1);}
 Tick(measured);assert(measured.park_stage_==2 && !measured.error);
 for(int p:{3071,3039}){
  clock_us=1000;auto m=fixture(p);
  for(int n=0;n<52;++n)Tick(m);
  assert(m.park_stall_.Active() && m.park_stage_==1 && !m.position_settled_);
  assert(m.sent[3]==(p>3055?3050:3060));
  m.cycle_feedback_.motors[3].position=3055;
  Tick(m);assert(m.sent[3]==3055 && m.park_stage_==1 && !m.position_settled_);
  for(int n=0;n<20;++n){Tick(m);assert(m.park_stage_==1);}
  Tick(m);assert(m.park_stage_==2 && !m.error);
 }
 clock_us=1000;auto fail=fixture(3071);
 for(int n=0;n<160 && !fail.error;++n)Tick(fail);
 assert(fail.error && fail.park_stage_==1);
 clock_us=1000;auto normal=fixture(3055);for(int n=0;n<23;++n)Tick(normal);
 assert(normal.park_stage_==2 && !normal.park_stall_.Active());
#endif
 std::cout<<"PASS extracted PARK adapter: mode/corridor gate, single boost, new original TX + 200ms before Stage2, ERROR on persistent stall\n";
}
"""
with tempfile.TemporaryDirectory(prefix='park-stall-') as tmp:
 d=Path(tmp)
 for name,cpp,flags in [('unit',unit,[]),('fsm',code,[]),('disabled',code,['-DMOTOR_PARK_STALL_COMPENSATION_RANGE_VERIFIED=0']),('pwm',code.replace('#define MOTOR_CONTROL_MODE 1','#define MOTOR_CONTROL_MODE 0'),[])]:
  (d/'test.cpp').write_text(cpp)
  subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',*flags,'-I'+str(root/'main'),str(d/'test.cpp'),'-o',str(d/'test')],check=True)
  subprocess.run([str(d/'test')],check=True)
# Real communication failures invalidate feedback then enter existing ERROR, only in compensation.
comm=block(source,'void MotorInterface::HandleCommunicationFailure(')
assert 'park_stage_ == 1 && park_stall_.Active()' in comm
assert comm.index('cycle_feedback_ = {}')<comm.index('EnterError()')
tx=block(source,'esp_err_t MotorInterface::SendSyncPosition(')
assert tx.index('SendRequest(')<tx.index('park_stall_.Transmitted(')
process=block(source,'void MotorInterface::CommProcess(')
assert process.index('PARK_MAX_TRACKING_ERROR')<process.index('UpdateParkStallCompensation(now_us)')
print('PASS production hook order: existing safety checks before compensation; real TX callback; communication error path')
