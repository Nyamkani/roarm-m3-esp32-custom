#!/usr/bin/env python3
"""Host C++: actual record/store implementation + real INIT/readiness hooks. No devices."""
from pathlib import Path
import subprocess, tempfile, sys, json
sys.dont_write_bytecode=True
from parking_sequence_check import block
root=Path(__file__).resolve().parents[1]
source=(root/'main/motor_interface.cpp').read_text()
with tempfile.TemporaryDirectory() as tmp:
 d=Path(tmp)
 (d/'esp_err.h').write_text('#pragma once\nusing esp_err_t=int; constexpr int ESP_OK=0,ESP_FAIL=-1,ESP_ERR_INVALID_ARG=2,ESP_ERR_NOT_SUPPORTED=3;\n')
 (d/'nvs.h').write_text(r"""
#pragma once
#include "esp_err.h"
#include <vector>
#include <cstring>
#include <cstdint>
using nvs_handle_t=int;
constexpr int NVS_READONLY=0,NVS_READWRITE=1,ESP_ERR_NVS_NOT_FOUND=4,ESP_ERR_NVS_INVALID_LENGTH=5;
inline std::vector<uint8_t> blob;inline int init_error=0,commit_error=0,writes=0,opens=0;
inline esp_err_t nvs_open(const char*,int mode,nvs_handle_t* h){++opens;*h=1;return blob.empty()&&mode==0?ESP_ERR_NVS_NOT_FOUND:ESP_OK;}
inline void nvs_close(nvs_handle_t){}
inline esp_err_t nvs_get_blob(nvs_handle_t,const char*,void* out,size_t* n){if(*n<blob.size())return ESP_ERR_NVS_INVALID_LENGTH;*n=blob.size();std::memcpy(out,blob.data(),*n);return ESP_OK;}
inline esp_err_t nvs_set_blob(nvs_handle_t,const char*,const void* p,size_t n){++writes;blob.assign((const uint8_t*)p,(const uint8_t*)p+n);return ESP_OK;}
inline esp_err_t nvs_commit(nvs_handle_t){return commit_error;}
""")
 (d/'nvs_flash.h').write_text('#pragma once\n#include "nvs.h"\ninline esp_err_t nvs_flash_init(){return init_error;}\n')
 cpp=r"""
#include "calibration_store.h"
#include "application_readiness.h"
#include "nvs.h"
#include <cassert>
#include <cstdio>
using namespace arm_calibration;
CalibrationData fixture(){ // Synthetic software fixture, never written to a physical device.
 CalibrationData d;int z[7]={2047,2047,2047,1024,2047,2047,0},dir[7]={-1,1,-1,1,1,-1,1};
 int lo[7]={0,1023,1023,1024,1023,0,700},hi[7]={4095,3071,3071,3071,3071,4095,3396};
 for(int i=0;i<7;++i)d.servos[i]={uint8_t(11+i),int16_t(z[i]),int8_t(dir[i]),int16_t(lo[i]),int16_t(hi[i])};
 d.shoulder_pair_sum_raw=4094;d.mechanical_reference_verified=true;return d;
}
int main(){
 assert(!Load().persisted && !Load().valid);
 auto d=fixture();assert(MapperCompatible(d));auto b=Encode(d,1);auto s=Decode(b.data(),b.size());assert(s.valid&&s.generation==1);
 for(size_t i=0;i<b.size();++i){auto bad=b;bad[i]^=1;assert(!Decode(bad.data(),bad.size()).valid);}
 assert(!Decode(b.data(),b.size()-1).valid);
 for(int what=0;what<7;++what){auto bad=d;
 if(what==0)bad.schema_version=99;
 if(what==1)bad.servos[2].servo_id=12;
 if(what==2)bad.servos[0].maximum_raw=4096;
 if(what==3)bad.mechanical_reference_verified=false;
 if(what==4)bad.servos[0].zero_raw++;
 if(what==5)bad.servos[0].direction=1;
 if(what==6)bad.shoulder_pair_sum_raw++;
 auto wire=Encode(bad,1);assert(!Decode(wire.data(),wire.size()).valid);}
 blob.assign(b.begin(),b.end());assert(Load().valid);blob[5]^=1;assert(!Load().valid);blob.clear();
 init_error=ESP_FAIL;assert(!Load().valid);init_error=0;
 #if ARM_CALIBRATION_REGISTRATION_ENABLE
 assert(StoreApproved(d,1,false)==ESP_ERR_INVALID_ARG&&writes==0);
 auto unverified=d;unverified.mechanical_reference_verified=false;
 assert(StoreApproved(unverified,1,true)==ESP_ERR_INVALID_ARG&&writes==0);
 assert(StoreApproved(d,1,true)==ESP_OK&&writes==1);assert(Load().valid);
 commit_error=ESP_FAIL;assert(StoreApproved(d,2,true)==ESP_FAIL);
 #else
 assert(StoreApproved(d,1,true)==ESP_ERR_NOT_SUPPORTED&&writes==0);
 #endif
 application_readiness::Inputs i{true,true,true,true,true,false,false};assert(application_readiness::Ready(i));
 for(int n=0;n<7;++n){auto j=i;switch(n){case 0:j.initialized=false;break;case 1:j.calibrated=false;break;case 2:j.armed=false;break;case 3:j.full_home=false;break;case 4:j.feedback=false;break;case 5:j.unknown=true;break;case 6:j.pending=true;break;}assert(!application_readiness::Ready(j));}
 std::puts("PASS record/CRC/schema/ID/range/mechanical/mapper + mock NVS + readiness policy");
}
"""
 (d/'test.cpp').write_text(cpp)
 for enabled in (0,1):
  subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',f'-DARM_CALIBRATION_REGISTRATION_ENABLE={enabled}','-I'+str(d),'-I'+str(root/'main'),str(d/'test.cpp'),str(root/'main/calibration_store.cpp'),'-o',str(d/'test')],check=True)
  subprocess.run([str(d/'test')],check=True)
 # Real INIT implementation and READY predicate compiled with task/clock substitutes.
 init=block(source,'void MotorInterface::StateInit()')
 reason=block(source,'const char* MotorInterface::GetApplicationReadyReason() const')
 transition=block(source,'void MotorInterface::ChangeState(')
 transition=transition[:transition.index('    // A transition invalidates')]+ '    state_=next;\n}'
 home=source[source.index('                session_full_home_.store(home_scope_active_'):]
 home=home[:home.index(';')+1]
 stub=r"""
#include "application_readiness.h"
#include "position_move.h"
#include <atomic>
#include <cstring>
#include <cassert>
#include <cstdio>
#define ESP_LOGI(...)
#define ESP_LOGW(...)
inline int64_t clock_us=100000;
inline int64_t esp_timer_get_time(){return clock_us;}
enum class MotorInterfaceState{INIT,READY,DISARMED,ARMING,ARMED,HOMING,PARKING,DISARMING,BOOT_RECOVERY,ERROR,FAULT_HOLD};
enum class MotorInitState{COMPLETE,ERROR};
enum class MotorCommState{IDLE};
enum class HomeScope{FULL,BASE_ONLY};
enum class ServoRequest{NONE,HOME};
struct MotorInterface {
 MotorInterfaceState state_=MotorInterfaceState::INIT;MotorInitState init_state_=MotorInitState::COMPLETE;
 std::atomic<bool> initialization_complete_{false},session_full_home_{false},boot_scan_verified_{true};
 std::atomic<uint32_t> application_feedback_ms_{101};std::atomic<ServoRequest> servo_request_{ServoRequest::NONE};
 int init_mismatch_count_=0,init_torque_on_count_=0,current_motor_index_=0,init_torque_on_mask_=0,init_mode_mismatch_mask_=0;
 bool boot_recheck_mode_after_off_=false,calibrated=true;
 position_move::Status status=position_move::Status::IDLE;HomeScope home_scope_active_=HomeScope::FULL;
 static constexpr int FEEDBACK_TIMEOUT_US=30000;
 void ProcessMotorInitialization(){} void ChangeCommState(MotorCommState){} void EnterError(){ChangeState(MotorInterfaceState::ERROR);}
 bool IsInitializationComplete()const{return initialization_complete_;}bool IsCalibrationValid()const{return calibrated;}
 MotorInterfaceState GetState()const{return state_;}position_move::Status GetPositionMoveStatus()const{return status;}
 void StateInit();void ChangeState(MotorInterfaceState);const char* GetApplicationReadyReason()const;
 bool ready()const{return std::strcmp(GetApplicationReadyReason(),"READY")==0;}
 void VerifiedFullHome(){
"""+home+r"""
 }
};
"""
 tests=r"""
int main(){
 MotorInterface m;m.StateInit();assert(m.IsInitializationComplete()&&m.state_==MotorInterfaceState::READY&&!m.ready());
 MotorInterface torque;torque.init_torque_on_count_=1;torque.StateInit();assert(!torque.IsInitializationComplete()&&torque.state_==MotorInterfaceState::BOOT_RECOVERY);
 MotorInterface mismatch;mismatch.init_mismatch_count_=1;mismatch.StateInit();assert(!mismatch.IsInitializationComplete());
 m.ChangeState(MotorInterfaceState::ARMING);m.ChangeState(MotorInterfaceState::ARMED);assert(!m.ready());
 m.home_scope_active_=HomeScope::BASE_ONLY;m.VerifiedFullHome();assert(!m.ready());
 m.home_scope_active_=HomeScope::FULL;m.VerifiedFullHome();assert(m.ready());
 m.calibrated=false;m.session_full_home_=false;
 assert(!m.ready()); // bypass cannot replace FULL HOME
 m.VerifiedFullHome();assert(m.ready()==application_readiness::CalibrationBypassActive());
 assert(!m.IsCalibrationValid()); // never forge the diagnostic flag
 m.initialization_complete_=false;assert(!m.ready());m.initialization_complete_=true;
 clock_us=130000;assert(!m.ready());clock_us=100000;
 m.status=position_move::Status::UNKNOWN;assert(!m.ready());m.status=position_move::Status::IDLE;
 m.ChangeState(MotorInterfaceState::DISARMING);assert(!m.ready());
 m.ChangeState(MotorInterfaceState::ARMED);assert(!m.ready());
 m.calibrated=true;m.VerifiedFullHome();assert(m.ready());
 for(auto state:{position_move::Status::RUNNING,position_move::Status::SETTLED,position_move::Status::STOPPING,position_move::Status::STOPPED_HOLD}){m.status=state;assert(m.ready());}
 m.status=position_move::Status::UNKNOWN;assert(!m.ready());m.status=position_move::Status::IDLE;
 clock_us=130000;assert(!m.ready());clock_us=100000;
 m.servo_request_=ServoRequest::HOME;assert(!m.ready());m.servo_request_=ServoRequest::NONE;
 for(auto next:{MotorInterfaceState::PARKING,MotorInterfaceState::DISARMING,MotorInterfaceState::HOMING,MotorInterfaceState::ERROR,MotorInterfaceState::FAULT_HOLD,MotorInterfaceState::BOOT_RECOVERY}){
 m.initialization_complete_=true;m.state_=MotorInterfaceState::ARMED;m.session_full_home_=true;m.ChangeState(next);assert(!m.ready()&&!m.session_full_home_);
 }
 MotorInterface reboot;assert(!reboot.session_full_home_&&!reboot.ready());
 std::puts("PASS real INIT/readiness/transition hooks: FULL vs BASE, session reset, MOVE/HOLD, freshness/UNKNOWN");
}
"""
 (d/'hooks.cpp').write_text(stub+'void MotorInterface::StateInit()'+init+'const char* MotorInterface::GetApplicationReadyReason() const'+reason+'void MotorInterface::ChangeState(MotorInterfaceState next)'+transition+tests)
 for bypass in (0,1):
  subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror',f'-DMOTOR_CALIBRATION_TEST_BYPASS={bypass}','-I'+str(root/'main'),str(d/'hooks.cpp'),'-o',str(d/'hooks')],check=True)
  subprocess.run([str(d/'hooks')],check=True)
  print(f'PASS Calibration bypass={bypass}, true calibration flag preserved')
 # Check that FULL grant follows all existing HOME final feedback/reference checks.
 grant=source.index('session_full_home_.store(home_scope_active_')
 assert source.rfind('std::abs(pos - HOME_REFERENCE_RAW[i]) > allowed_error',0,grant)>source.rfind('else\n            {',0,grant)
 assert 'session_full_home_.store(false)' in block(source,'void MotorInterface::HandleCommunicationFailure()')
 assert 'MOTOR_POSITION_MOVE_OUTPUT_ENABLE 0' in (root/'main/position_move.h').read_text()
 assert 'MOTOR_POSITION_STOP_OUTPUT_ENABLE 0' in (root/'main/position_move.h').read_text()
 print('PASS FULL final-check hook, communication revocation, physical output gates OFF')

 # Compile the production T220 formatter, using only a mock boot-loaded record.
 main=(root/'main/main.cpp').read_text()
 begin=main.index('        const auto& cal = motor_interface.GetCalibrationSnapshot();')
 body=main[begin:main.index('        return;',begin)]
 formatter=r"""
#include "calibration_record.h"
#include <cstdio>
struct Motor { arm_calibration::Snapshot snapshot; const auto& GetCalibrationSnapshot(){return snapshot;} } motor_interface;
void emit() {
"""+body+r"""
}
int main(){
 emit();
 auto& s=motor_interface.snapshot;s.persisted=true;s.record_verified=true;s.data.mechanical_reference_verified=false;s.reason="MECHANICAL_UNVERIFIED";
 int z[7]={2047,2047,2047,1024,2047,2047,0},dr[7]={-1,1,-1,1,1,-1,1};
 int lo[7]={0,1023,1023,1024,1023,0,700},hi[7]={4095,3071,3071,3071,3071,4095,3396};
 for(int i=0;i<7;++i)s.data.servos[i]={uint8_t(11+i),int16_t(z[i]),int8_t(dr[i]),int16_t(lo[i]),int16_t(hi[i])};
 s.data.shoulder_pair_sum_raw=4094;s.mapper_compatible=true;emit();
 s.data.mechanical_reference_verified=true;s.valid=true;s.reason="VALID";emit();
}
"""
 (d/'json.cpp').write_text(formatter)
 subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I'+str(root/'main'),str(d/'json.cpp'),'-o',str(d/'json')],check=True)
 lines=subprocess.check_output([str(d/'json')],text=True).splitlines()
 sys.path.insert(0,str(root/'gui'))
 from app.protocol import validate_response
 data=[validate_response(json.loads(line)) for line in lines]
 assert data[0]['zero_raw']==[None]*7 and not data[0]['persisted']
 assert data[1]['persisted'] and data[1]['record_verified'] and not data[1]['calibration_valid']
 assert data[2]['calibration_valid'] and data[2]['raw_limits'][6]==[700,3396]
 print('PASS production T220 C++ JSON -> GUI parser (missing/unverified/valid records)')
