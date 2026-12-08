#!/usr/bin/env python3
"""Actual extracted PARK FSM, settlement and packet construction; mocked UART.

Reuses the park_dual_check fixture declarations, never a Python motion model.
"""
from pathlib import Path
import sys,re,subprocess,tempfile
sys.dont_write_bytecode=True
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'tools'))
from parking_sequence_check import block
ns={}
base=(root/'tools/park_dual_check.py').read_text().split('with tempfile.TemporaryDirectory() as d:')[0]
exec(compile(base,'park_dual_harness','exec'),ns)
code=ns['code'];s=ns['s']
code=code[:code.index('int main(){')]
code=code.replace('bool ValidateFeedback(const MotorFeedbackFrame&,int64_t){return true;}',
    'bool ValidateFeedback(const MotorFeedbackFrame& f,int64_t now){for(auto& v:f.motors)if(!v.valid || now<v.timestamp_us || now-v.timestamp_us>30000)return false;return true;}')
code=code.replace('#include <vector>','#include <vector>\n#include <iostream>\n#include <array>')
code=code.replace('int64_t esp_timer_get_time(){return 1000;}','int64_t clock_us=1000; int64_t esp_timer_get_time(){return clock_us;}')
code=code.replace('int64_t timestamp_us=0;', 'int64_t timestamp_us=0;bool valid=true;')
code=code.replace('int timeout_logs=0;void LogParkTimeout()const {}','int timeout_logs=0;void LogParkTimeout(){++timeout_logs;}')
code=code.replace('void ResetPositionSettlement(){position_settled_=false;}','void ResetPositionSettlement(){position_settled_=false;position_settlement_.Reset();}')
track=s[s.index('static int64_t last_shoulder_log_us',s.index('void MotorInterface::CommProcess()')):]
track=block(track,'for (size_t i = 0; i < MOTOR_COUNT; ++i)')
move=block(s,'if (now_us - park_last_goal_us_ >= PARK_GOAL_PERIOD_US)')
complete=block(s[s.index('void MotorInterface::CommComplete()'):],'if (state_ == MotorInterfaceState::PARKING &&\n        park_phase_ == ParkPhase::MOVE)')
select=block(s,'bool MotorInterface::IsParkStageServo(')
send=block(s,'esp_err_t MotorInterface::SendSyncPosition(')
# Use the actual ID selection / range validation / little-endian payload construction loop.
pack=send[send.index('    size_t servo_count'):send.index('    if (servo_count == 0)')]
extra='''
 using MotorCommandFrame=MotorFeedbackFrame;
 static constexpr int PARK_MAX_TRACKING_ERROR=160;
 static constexpr int64_t PARK_GOAL_PERIOD_US=10000,FEEDBACK_TIMEOUT_US=30000;
 MotorFeedbackFrame cycle_command_;
 position_settlement::Observer position_settlement_;
 bool cycle_write_sent_=true;
 enum class HomePhase{MOVE_SHOULDER,SETTLE_SHOULDER};
 HomePhase home_phase_=HomePhase::MOVE_SHOULDER;
 struct Servo {int id;int GetID()const{return id;}};
 Servo motors_[7]={{11},{12},{13},{14},{15},{16},{17}};
 static constexpr int16_t PARK_ELBOW_INTERMEDIATE=3055;
 int16_t ParkStageGoal(size_t index)const STAGE_GOAL
 bool IsParkStageServo(size_t index)const SELECT
 void Move() MOVE
 void Track() TRACK
 bool EvaluatePositionSettlement(const MotorCommandFrame& goals,uint8_t mask) EVAL
 void Complete() COMPLETE
 std::array<int,7> sent{};
 int Packet(){
  constexpr int POSITION_SIZE=2,ESP_ERR_INVALID_ARG=-1;
  uint8_t ids[7]{},position_data[14]{};
  const auto& command=park_command_;
  PACK
  for(size_t j=0;j<servo_count;++j){sent[ids[j]-11]=position_data[j*2]+256*position_data[j*2+1];
   position_settlement_.Transmitted(ids[j]-11,sent[ids[j]-11],true,clock_us);}
  cycle_command_=park_command_;
  return servo_count;
 }
'''
for k,v in [('STAGE_GOAL',block(s,'int16_t MotorInterface::ParkStageGoal(')),('SELECT',select),('MOVE',move),('TRACK','{for(size_t i=0;i<MOTOR_COUNT;++i)'+track+'}'),('EVAL',block(s,'bool MotorInterface::EvaluatePositionSettlement(')),('COMPLETE',complete),('PACK',pack)]:
 extra=re.sub(r'\b'+k+r'\b',lambda _:v,extra)
code=code.replace('enum class MotorInterfaceState{DISARMING,ERROR}', 'enum class MotorInterfaceState{DISARMING,ERROR,HOMING}')
code=code.replace(' void StateParking()',extra+'\n void StateParking()')
code+=r'''
void Tick(MotorInterface& m){
 clock_us+=10000;m.now_us=clock_us;
 for(auto& f:m.cycle_feedback_.motors)f.timestamp_us=clock_us;
 auto previous=m.sent;
 m.Track();assert(!m.error);m.Move();assert(m.Packet()==7);
 for(int i=0;i<7;++i)assert(std::abs(m.sent[i]-previous[i])<=5);
 m.Complete();m.StateParking();
}
int main(){
 MotorInterface m;
 int entry[]={2047,1023,3071,3117,2013,2000,2000};
 for(int i=0;i<7;++i)m.input.motors[i].position=entry[i];
 for(int n=0;n<3;++n)m.StateParking();
 assert(!m.error && m.park_command_initialized_);
 for(int i=0;i<7;++i)assert(m.park_command_.motors[i].target_position==entry[i]);
 m.cycle_feedback_=m.input;m.cycle_feedback_.motors[3].position=3081;
 m.Track();assert(!m.error);m.Seed();assert(m.Packet()==7 && m.sent[3]==3117);
 for(int n=0;n<22;++n)Tick(m);
 assert(m.park_stage_==1 && (m.park_completed_stages_&1));
 // Intermediate ID14 must finish before wrist can move; final goal is not sent.
 for(int n=0;n<50;++n){Tick(m);assert(m.park_stage_==1 && m.sent[3]!=3030 && m.sent[4]==2013);}
 assert(m.sent[3]==3055);
 m.cycle_feedback_.motors[3].position=3055;
 for(int n=0;n<21;++n)Tick(m);
 assert(m.park_stage_==2);
 for(int stage=2;stage<=3;++stage){
  for(int n=0;n<50;++n){Tick(m);assert(m.park_stage_==stage && m.sent[3]==3055);}
  m.cycle_feedback_.motors[stage+2].position=2047;
  for(int n=0;n<21;++n)Tick(m);
  assert(m.park_stage_==stage+1 && (m.park_completed_stages_&(1<<stage)));
 }
 assert((m.park_completed_stages_&12)==12);
 // ID17 still short: cannot enter elbow stage.
 for(int n=0;n<50;++n){Tick(m);assert(m.park_stage_==4 && m.sent[3]==3055);}
 m.cycle_feedback_.motors[6].position=2047;
 // Previously completed ID15/16 must be rechecked alongside ID17.
 for(int i=4;i<=6;++i){
  m.cycle_feedback_.motors[i].position=2036;
  for(int n=0;n<25;++n){Tick(m);assert(m.park_stage_==4 && !m.position_settled_);}
  m.cycle_feedback_.motors[i].position=2047;
  m.cycle_feedback_.motors[i].velocity=51;
  for(int n=0;n<25;++n){Tick(m);assert(m.park_stage_==4);}
  m.cycle_feedback_.motors[i].velocity=0;
  m.cycle_feedback_.motors[i].valid=false;
  Tick(m);assert(m.park_stage_==4);m.cycle_feedback_.motors[i].valid=true;
 }
 // Current simultaneous stability cannot substitute missing historical completion.
 m.park_completed_stages_=0;
 for(int n=0;n<25;++n){Tick(m);assert(m.park_stage_==4);}
 assert(m.position_settled_);
 m.cycle_write_sent_=false;Tick(m);assert(!m.position_settled_);
 m.cycle_write_sent_=true;
 Tick(m);
 for(int n=0;n<30;++n){m.Complete();assert(!m.position_settled_);} // reused timestamp
 clock_us+=30001;m.Complete();assert(!m.position_settled_); // stale complete frame
 for(int n=0;n<25;++n){m.cycle_feedback_.motors[5].position=n%2 ? 2045:2049;
  Tick(m);assert(!m.position_settled_);} // within tolerance but >2-count window
 m.cycle_feedback_.motors[5].position=2047;
 m.park_completed_stages_=15;
 // New fault invalidates the accumulated window, not just a latched boolean.
 m.cycle_feedback_.motors[4].position=2036;Tick(m);
 m.cycle_feedback_.motors[4].position=2047;
 for(int n=0;n<20;++n){Tick(m);assert(m.park_stage_==4 && m.sent[3]==3055);}
 Tick(m);assert(m.park_stage_==5 && (m.park_completed_stages_&0x1c)==0x1c);
 assert(m.sent[3]==3055); // Entering Stage5 itself does not issue an extra packet.
 Tick(m);assert(m.sent[3]==3050);
 // Intermediate settlement cannot count toward final 3030 settlement.
 for(int n=0;n<30;++n){Tick(m);assert(m.park_stage_==5 && !m.position_settled_);}
 assert(m.sent[3]==3030);
 for(int n=0;n<70;++n){m.cycle_feedback_.motors[3].position=m.park_command_.motors[3].target_position;Tick(m);}
 assert(m.state_==MotorInterfaceState::DISARMING); // Not a Torque OFF claim.
 std::cout<<"PASS actual PARK FSM: sequence, each distal stall, completed-joint drift, velocity/invalid feedback, history, fresh 200ms gate, ID14 HOLD then ramp, DISARMING\n";
}
'''
with tempfile.TemporaryDirectory(prefix='park-gate-') as directory:
    p=Path(directory)
    (p/'test.cpp').write_text(code)
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I',str(root/'main'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
    subprocess.run([str(p/'test')],check=True)
