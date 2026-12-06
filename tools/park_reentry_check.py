#!/usr/bin/env python3
"""Host regression: bounded near-PARK paths and production timeout diagnostics."""
from pathlib import Path
import subprocess
import tempfile
from parking_sequence_check import block
ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "main/motor_interface.cpp").read_text()
helper = block(source, "void MotorInterface::LogParkTimeout() const")
code = r'''
#include "park_shoulder_path.h"
#include <cassert>
#include <cstdio>
#include <cstddef>
#define ESP_LOGE(tag, ...) do { std::printf(__VA_ARGS__); std::putchar('\n'); } while(0)
int64_t esp_timer_get_time(){return 15000001;}
struct Feedback {bool valid=false;int position=0,velocity=0;int64_t timestamp_us=0;};
struct MotorInterface {
 static constexpr size_t MOTOR_COUNT=2;
 int SERVO_IDS[2]={12,13}, PARK_GOALS[2]={1023,3071};
 struct {Feedback motors[2];} park_last_valid_feedback_;
 struct Command {int target_position=0;};
 struct {Command motors[2];} park_command_;
 int park_phase_=2,park_stage_=0,comm_state_=4;
 bool park_command_initialized_=true;
 void LogParkTimeout() const;
};
void MotorInterface::LogParkTimeout() const HELPER
void check(int a,int b,bool expected){
 park_shoulder::Path p;
 assert(p.Begin(a,b,1023,3071,5)==expected);
 if(!expected)return;
 assert(p.A()==a && p.B()==b);
 for(int i=0;i<1000;++i){
  int pa=p.A(),pb=p.B();p.Advance();
  assert(std::abs(p.A()-pa)<=5 && std::abs(p.B()-pb)<=5);
  assert(std::abs(p.A()+p.B()-4094)<=12);
 }
 assert(p.A()==1023 && p.B()==3071);
}
int main(){
 for(int da=-10;da<=10;++da)for(int db=-10;db<=10;++db)
  check(1023+da,3071+db,std::abs(da+db)<=12);
 check(1021,3071,true);check(1023,3071,true);
 check(1012,3071,false);check(1034,3071,false);
 check(3126,977,true);check(980,3111,true);
 check(1100,3100,false);check(-1,3071,false);
 MotorInterface m;
 m.park_last_valid_feedback_.motors[0]={true,1001,0,14000000};
 m.park_command_.motors[0].target_position=1023;
 m.LogParkTimeout();
}
'''
code = code.replace("HELPER", helper)
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)
    (p/"test.cpp").write_text(code)
    subprocess.run(["g++","-std=c++17","-Wall","-Wextra","-Werror","-I",str(ROOT/"main"),str(p/"test.cpp"),"-o",str(p/"test")],check=True)
    output=subprocess.check_output([str(p/"test")],text=True)
    for value in ("phase=2 stage=0 comm=4", "last_valid_position=1001", "target_error=22 tracking_error=22", "age_us=1000001", "feedback=UNAVAILABLE; errors=NA"):
        assert value in output, value
assert "Send" not in helper and "Read" not in helper
assert "park_last_valid_feedback_ = cycle_feedback_" in source
assert "park_last_valid_feedback_ = {};" in source
print("PASS 441 boundary pairs, near/far admission, initial HOLD, increments <=5, coupling <=12, exact goals, timeout diagnostic values")
