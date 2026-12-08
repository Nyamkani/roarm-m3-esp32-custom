# RoArm-M3 UART 테스트 GUI — Phase 1 Diagnostics / Phase 2 Manual Control

Ubuntu 24.04 / Python 3 / PySide6 / pyserial 기반 독립 실행 애플리케이션입니다.
ROS/ROS2, 서버, 데이터베이스를 사용하지 않습니다. 기존 펌웨어는 변경하지 않습니다.
프로토콜 기준은 `feature/homing-fsm-gated`의 `main/main.cpp` 실제 응답이며,
`docs/CURRENT_FIRMWARE_COMMANDS.md`, `docs/JSON_COMMUNICATION_PROTOCOL.md`,
`main/arm_command_interface.cpp`, `main/motor_interface.h`를 함께 확인했습니다.

## v0.2.4 현재 GUI/펌웨어 상태 (2026-12-06)

기준 펌웨어: [v0.2.4 `c5bf014`](https://github.com/Nyamkani/roarm-m3-esp32-custom/commit/c5bf01468871156720ce172cce19bac4957d4303). 이 아래의 오래된 개발 기록 중 MOVE/STOP 출력 OFF 및 실기 미시험 문구는 이전 빌드를 설명합니다. **현재 커밋된 개발용 기본값**은 Calibration Bypass=1, MOVE 출력=1, STOP 출력=1입니다. 정식 캘리브레이션이나 안전 인증을 뜻하지 않습니다.

- UART **CLI** 실기에서 T102 MOVE → T241 STOPPED_HOLD → 서로 다른 목표의 T102 MOVE(SETTLED)가 확인되었습니다. 이 시험은 **GUI 실기 검증이 아닙니다**.
- 현재 GUI에는 POSITION 패널의 관절 각도 입력, T240 속도 설정(조건: DISARMED), T241 감속 STOP, T221 현재 자세 불러오기 및 상태 조회가 이미 구현돼 있습니다. 다만 이 경로를 실제 장치에서 검증한 기록은 없습니다.
- 일반 JSON 입력은 명시적 승인 후 RAW 쓰기를 허용합니다. 전용 POSITION 조작과 응답 소유권을 분리하며, 펌웨어의 상태·안전 검사는 그대로 적용됩니다. 아래 2026-12-07 GUI 통합 항목을 참고하세요.
- T241은 물리 비상정지가 아니라 소프트웨어 감속 HOLD입니다. `STOPPED_HOLD`는 Torque OFF가 아닙니다. 동일한 중단 목표의 단순 재전송은 `INTERRUPTED_TARGET`으로 거부될 수 있으므로 재개는 새 T102 목표로 수행합니다.

## 실행

저장소 루트에서:

```bash
cd gui
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python main.py
```

Ubuntu에 venv가 없다면 `python3-venv` 패키지가 필요합니다. Qt가 xcb 라이브러리
누락을 보고하면 해당 오류에 맞게 시스템 패키지를 설치합니다
(예: `libxcb-cursor0`). 화면이 없는 환경에서는 아래 offscreen 검증을 사용합니다.

UART0 포트를 선택하고 기본 115200 baud로 연결합니다. ESP-IDF monitor 등
동일 포트를 사용하는 프로그램은 먼저 닫습니다. 포트 접근 권한이 없으면
사용자의 `dialout` 그룹 및 장치 권한을 확인합니다.

포트 개방 시 ESP32가 재부팅될 수 있습니다. GUI는 연결 시 어떤 명령도 전송하지
않으며 DTR/RTS를 따로 토글하지 않습니다. 드라이버의 개방 동작에 따른 리셋은
방지한다고 보장하지 않습니다. 부팅 로그가 끝난 후 조회 버튼을 사용하세요.

## 화면과 지원 명령

- **Connection:** 포트 검색/새로고침, 포트/baud 선택, 연결·해제·상태.
- **Command:** JSON 입력, Send, 최근 20개 명령, 결과/지연 표시, 7개 조회 버튼.
- **Status:** Motor `state`, `motion_state`, `operation`, `operation_status`를
  별도로 표시합니다. 상단 요약은 Manual Control과 동일한 T211 기준이며 freshness도 공유합니다.
  T219/T220/T229 등은 각 T 상세 탭에 보존하여 T211 요약을 덮어쓰지 않습니다.
- **Servo Feedback:** ID11–17 위치·속도 raw 값, 호스트 수신 시각,
  펌웨어 `oldest_age_us`, 전체 스냅샷 유효성. 개별 서보 통신 성공을 추정하지 않습니다.
- **Pose View:** Servo Feedback 옆 탭에 펌웨어 기반 6관절 3D 진단 모델,
  관절별 encoder/각도/속도/freshness와 유효한 FK xyz를 표시합니다.
- **Log:** 시간과 TX/RX/ESP-IDF/ERROR 구분, 최근 3000행, 지우기.
- **Manual Control:** Status 옆 탭. 명시적으로 승인한 Servo ON, Parking,
  BASE_ONLY/FULL HOME, No Park OFF, ERROR Recovery 및 비동기 결과 추적.

| 명령 | 표시 내용 | 해석 |
|---|---|---|
| T211 | FSM, motion, operation, 안전/준비 플래그, HOME phase | `state`와 `operation_status`는 별개 |
| T219 | initialization_status, complete, calibration, move, execution_enabled | 초기화 실행 명령이 아님 |
| T220 | schema_version, record_verified, persisted, zero/direction/limits 등 | null은 미확정; 0으로 치환하지 않음 |
| T221 | servo_ids, positions, velocities, oldest_age_us | 현재 소스는 기존 스냅샷을 검증하며 새 서보 읽기를 요청하지 않음 |
| T222 | HOME 정책 게이트 및 fault 당시 기록 | 현재 토크 상태나 동작 허가가 아님 |
| T229 | state, operation/status, phase/stage, targets, fault_hold_status | phase 10은 stage 0–3으로 이름 변환; invalid target 사용 금지 |
| T230 | scan_verified, torque_on_mask, mode_mismatch_mask, torque_state_current | bit0=ID11, bit6=ID17; 마지막 INIT scan 이력, 현재 토크 검증 아님 |

T211/T221 자동 조회는 각각 선택할 수 있고 연결·재연결 시 항상 OFF입니다.
주기는 명령별 250/500/1000/2000/5000 ms 중 선택하며 기본은 500 ms입니다. 응답 지연 시 주기는
늘어나며 밀린 조회를 쌓지 않습니다. 응답 대기 중 수동 전송도 차단합니다.
Timeout은 연결 전 500–10000 ms 범위로 선택하며 기본 2000 ms입니다.

응답은 과거의 스냅샷입니다. T221은 수신 후 경과 시간을 계속 표시하고
2초가 지나면 GUI 기준 STALE로 표시합니다. 이 2초는 펌웨어의 freshness 기준이
아닙니다. 연결 해제 또는 T221 실패 시 raw 값을 비우고 UNKNOWN/오류로 표시합니다.

## Pose View — 펌웨어 기반 6관절 3D 진단 모델

QWidget + QPainter 직교 투영이며 OpenGL/ROS 의존성이 없습니다. 마우스 왼쪽 드래그로
시점을 회전하고 휠로 확대/축소하며 **Reset view**로 기본 시점으로 돌아갑니다.
기존 T221/Auto T221 응답만 소비합니다. 추가 통신이나 동작 명령을 보내지 않습니다.

### 기존 2D와의 차이 / 관절 변환

기존 HOME-relative 영점, shoulder 두 모터 평균 및 임의 허용치 64 counts,
임의 링크 120/100/70, roll 생략, 고정 gripper 기호를 제거했습니다.
`app/joint_mapper.py`는 `main/joint_mapper.cpp`의 `JointMapper::ToJointAngles()`를
기준으로 합니다. 4096 counts/rev, 각도 내부 단위 rad, 표시 단위 deg입니다.

| 관절 | Servo ID | 각도 (아래 count 식 × 2π/4096) |
|---|---|---|
| Base yaw | 11 | 2047 − raw11 |
| Shoulder pitch | 12/13 | raw12 − 2047 (ID13을 평균하지 않음) |
| Elbow pitch | 14 | raw14 − 1024 |
| Wrist pitch | 15 | raw15 − 2047 |
| Wrist roll | 16 | 2047 − raw16 |
| Gripper coordinate | 17 | raw17 (개폐 폭이 아님) |

모든 raw는 정수 0..4095이며 `abs(raw12+raw13−4094) <= 32` coupling 검사를 합니다.
Shoulder 피드백은 ±(π/2 + 1 count), elbow raw는 1024..3071,
gripper raw는 700..3396 범위입니다. C++처럼 관절각을 float32로 저장합니다.
잘못된 입력/결측/coupling 불일치는 클리핑하지 않고 INVALID로 그림을 제거합니다.

FK의 `ToServoPositions()` 검사는 피드백 검사보다 엄격합니다. Base/roll ±π,
shoulder/wrist ±π/2, elbow 0..π, gripper 700..3396 count에 해당하는 각도와
역변환 raw 표현 범위를 검사합니다. float32 경계값 비교도 동일하게 적용합니다.
피드백 변환은 유효하나 FK 조건을 만족하지 않으면 관절 정보는 남기되 **FK INVALID**,
xyz unavailable로 표시하고 3D 자세는 그리지 않습니다.

HOME reference `[2043,1703,2386,2927,1549,2048,2046]`는 테스트 입력일 뿐
기구학적 0도나 보정값이 아닙니다. 예를 들어 이때 shoulder는 약 −30.234°입니다.
`home_safety_config.h`의 기계적 검증 미완료 상태를 GUI가 보완하거나 안전 인증하지 않습니다.

### FK / 좌표계 / 파라미터 출처

`app/forward_kinematics.py`는 `main/arm_kinematics.cpp`의 `ArmKinematics::Forward()`를
이식하고 각 항의 누적 끝점을 별도로 계산합니다. 파라미터 단위는 mm입니다.

| 링크 | A | B | 유효 길이 및 오프셋 |
|---|---:|---:|---|
| L2 | 236.82 | 30.00 | hypot(A,B), atan2(B,A) |
| L3 | 144.49 | 0 | 동일 |
| L4/tool | 171.67 | 13.69 | 동일; EOAT A/B = 0/0 |

Shoulder 원점을 (0,0,0)으로 하고 Base 축은 +Z, base=0의 방사 방향은 +X,
양의 base 회전은 +X→+Y입니다. 별도 베이스 높이를 만들지 않습니다.
각 링크의 수직 기준 각도는 `a2=π/2−(s+t2)`, `a3=π/2−(e+s+t3)`,
`a4=π/2−(e+s+w+tE)`입니다. 각 링크 벡터는
`Li × (cos(ai)cos(base), cos(ai)sin(base), sin(ai))`이고 누적합이 끝점입니다.
`xyz`는 마지막 끝점, `t=s+e+w−π/2`, `r=roll`, `g=gripper`입니다.
C++의 float base 삼각함수 반환값도 float32로 근사합니다. 호스트 libm 구현에 따라
반올림 1 ULP 차이가 가능하므로 비교 허용오차는 xyz 0.0001 mm, t/r/g 1e-12 rad입니다.

네 끝점은 수식의 링크 분해이며 실제 서보 하우징 원점을 측정한 결과가 아닙니다.
Base와 Shoulder는 이 모델에서 같은 원점을 사용합니다. 회전 축을 붙인 여섯 프레임은
진단용 확장이고, 펌웨어가 완전한 6D 강체 변환/SE(3)를 제공한다고 가정하지 않습니다.

### Roll / Gripper의 명시적 한계

제조사의 [RoArm-M3 소개 및 관절 정의](https://docs.waveshare.net/RoArm-M3/Introduction/)와
로컬 mapper/FK 소스를 기준으로 7개 서보/6개 관절을 구분했습니다. 다만 확인한 소스는
roll/gripper 하우징의 정확한 프레임 원점, 축 오프셋, 손가락 기구학을 제공하지 않습니다.

ID16은 끝점의 명목상 tool 종축(`t` 기준; 고정 링크 오프셋 tE 제외)을 중심으로
방향 마커와 손가락 기호를 회전시킵니다. 이 축/원점 및 roll 영점 방향은 **추정**이며
화면의 `*`와 점선으로 구분합니다. ID16은 펌웨어와 같이 xyz를 변경하지 않습니다.
ID17은 `(gripper_counts−700)/(3396−700)` 정규화 좌표로 손가락 기호를 벌립니다.
기호의 길이/폭은 표시용이고 실제 mm 개폐 폭, 개폐 방향, 물리 aperture를 뜻하지 않습니다.
이 역시 xyz를 변경하지 않습니다. 정확한 툴 프레임과 개폐 관계는 실기/제조사 치수 검증이 필요합니다.

### 데이터와 freshness

옆 표에 6관절 이름, Servo ID, raw, 각도(deg), velocity(raw), freshness를 표시합니다.
Shoulder raw/velocity는 두 개, 각도는 한 개입니다. 속도는 외삽에 사용하지 않습니다.
Last T221 update는 호스트 현지 시각이며 `oldest_age_us`도 표시합니다.
`호스트 monotonic 수신 후 경과 + oldest_age_us/1e6 >= 2초`이면 **STALE**로
마지막 모델을 회색 처리합니다. 이는 기존 정책이며 현재 물리 자세나 안전의 보장이 아닙니다.
통신 전송 시간은 알 수 없습니다. 미수신/실패/잘못된 데이터/연결 종료 시 값을 지웁니다.

이 뷰는 raw 기반 **approximate diagnostic view**입니다. 실제 calibration 적용,
정밀 IK, 기계적 정확도 검증은 하지 않았으며 안전 제어나 동작 허가에 사용하지 않습니다.

## 안전 제한 및 통신 동작

일반 JSON 입력창에서 전송 가능한 JSON은 정확히 `{"T":211}` 형태의 7개 읽기 전용 명령뿐입니다.
추가 필드, 중복 키, 배열, 문자열/불리언/실수 T, 다중 JSON, NUL,
NaN/Infinity 및 미허용 명령은 거절합니다. 사용자 입력을 그대로 전달하지 않고
검증 후 정규화된 JSON 한 줄을 생성합니다. 통신 Worker도 write 직전 같은 정책을
재검사합니다. UI 변경만으로 동작 명령이 전송되지는 않습니다.

Servo ON/OFF, Parking, Homing, T231 ERROR Recovery는 아래 Manual Control의
별도 승인 경로에서만 허용합니다. JSON 입력창으로 이 경로를 우회할 수 없습니다.
MOVE, Calibration, 반복 동작 및 7개 allowlist 외의 임의 조회/명령은 차단합니다.
GUI는 안전 제어기나 E-stop이 아닙니다.

- 시리얼 개방/read/write/close는 QThread에서 수행합니다. 포트 검색도 별도
  QThread를 사용합니다. 종료 시 stop 요청 후 finished를 기다리며 UI를 막지 않습니다.
- CR, LF, CRLF를 처리하고 바이트 단위로 버퍼링하여 UTF-8/JSON 분할 수신을
  처리합니다. 한 read에 여러 행이 와도 각각 분리합니다.
- JSON 객체, ESP-IDF 일반 로그, 잘못된 JSON을 구분합니다. 최대 RX 행은 16 KiB이며
  초과 시 다음 행 끝까지 폐기하여 메모리 증가 및 조각 재해석을 방지합니다.
- 요청은 한 번에 하나만 진행합니다. UI는 busy 동안 추가 제출하지 않으며
  Worker mailbox도 1개로 제한합니다. 유효한 같은 T 응답만 패널에 반영합니다.
  다른 T/요청 없는 응답은 로그에만 남깁니다.
- `accepted`는 Manual Control의 ACK 접수만 의미하며 물리 동작 완료로 처리하지 않습니다.
- UART 요청 응답 Timeout, 통신 예외, T 없는 펌웨어 오류가 발생하면 연결을 종료하고 자동 조회를
  끕니다. 자동 재전송/재연결은 없습니다. 사용자가 로그 확인 후 다시 연결합니다.
- 요청 ID가 없어 T만으로 완전한 상관관계를 보장할 수 없습니다. Timeout 후
  연결 종료는 같은 세션에서 지연 응답을 다음 요청으로 오인하지 않기 위한 정책입니다.
  재연결 후에도 장치/OS에 남은 응답이 있을 수 있어 절대적인 식별 보장은 없습니다.

## Phase 2 Manual Control

모든 동작은 **연결 확인 → 새 T211 → 허용 조건 검사 → 기본 No인 승인 대화상자 →
승인 후 새 T211 → 조건 재검사 → 단일 동작 전송 → ACK → FSM 폴링** 순서입니다.
기존 스냅샷은 전송 승인으로 재사용하지 않습니다. 승인 중 state/operation/status가
바뀌면 전송하지 않고 다시 시작하도록 합니다. 마지막 T211의 Worker 수신 monotonic
시각부터 1초 이내에만 전송 허가가 유효하며 Worker도 write 직전 만료를 검사합니다.
펌웨어가 수신 직후 상태를 바꿀 수 있으므로 이 검사는 펌웨어의 최종 검사와 별개입니다.

| 버튼 | 전송 | GUI 허용 조건 | 완료 증거 |
|---|---|---|---|
| Servo ON | `{"T":210,"cmd":1}` | DISARMED | T211 ARMED |
| Parking | `{"T":210,"cmd":0}` | ARMED, vendor_park_enabled | ACK 후 DISARMED/PARK/COMPLETED 및 torque_off_verified=true; 새 진행 또는 승인 기준 상태와 변화 |
| Home BASE_ONLY | `{"T":217,"cmd":1}` | ARMED | ACK 후 ARMED/HOME/COMPLETED 및 home_phase=COMPLETED; 아래 완료 증거 정책 적용 |
| Home FULL | `{"T":217,"cmd":2}` | ARMED, 이번 연결의 GUI Parking 성공 이력 | BASE_ONLY와 동일 |
| Servo OFF (No Park) | `{"T":215,"cmd":0}` | ARMED / ARMING / BOOT_RECOVERY | DISARMED 및 torque_off_verified=true |
| ERROR Recovery | `{"T":231,"cmd":1}` | ERROR | ACK 후 INIT 재검사 경로를 거쳐 DISARMED 또는 BOOT_RECOVERY |

공통 조건은 최신 T211, 연결 유지, 다른 제어 작업 없음, 명시적 사용자 승인입니다.
Recovery를 제외한 동작은 POSITION 모드 및 torque_write_enabled=true도 확인합니다.
HOME compile gate, 실제 피드백 freshness, stillness, shoulder coupling, FULL HOME의
실제 PARK 시작 위치 등은 **펌웨어가 최종 검사**합니다. GUI의 Pose View는 이 조건을
검증하는 모델이 아닙니다. 별도의 MOVE/Calibration 명령은 구현하지 않습니다.

Parking 이력은 GUI가 ACK 및 PARK 진행/완료를 직접 확인한 같은 연결에서만 남습니다.
ARM을 거쳐 FULL HOME에 사용할 수 있지만 위치를 보증하지 않습니다. 재연결, 실패,
UNKNOWN, INIT/ERROR/HOMING/PARKING 등 관측 시 무효화하며, HOME/OFF/Recovery 전송 시
소비합니다. FULL HOME의 확인창은 이 제약과 Shoulder 토크 전환을 별도로 경고합니다.

**No Park OFF는 중력 낙하 위험이 있습니다.** 기계적 지지 확인과 전용 위험 경고의
명시적 승인이 필요합니다. 다른 제어 작업 진행 중에는 OFF도 비활성화됩니다.
이 버튼은 비상정지 수단이 아닙니다. 연결 해제, GUI 종료, Timeout, 오류 또는
Recovery 이후에 자동 OFF나 자동 Recovery를 호출하지 않습니다.

Recovery는 토크를 변경하지 않습니다. BOOT_RECOVERY 도달 시 결과는
`COMPLETED: 복구 경로 확인 — Servo OFF 완료 아님`으로 표시합니다.
BOOT_RECOVERY에서는 Servo ON을 차단합니다. INIT 자체가 조회 사이에 끝나면 중간
상태를 놓칠 수 있으므로 ERROR에서 ACK 후 도달한 최종 상태로 경로 종료를 판정합니다.
ACK 후에도 ERROR가 조회되면 재검사가 거부/실패/미진행된 것으로 FAILED 처리합니다.

### 스케줄러와 결과 정의

- 한 UART 요청만 outstanding입니다. 승인/재확인/ACK 동안 사용자 조회와 Auto 조회를
  잠시 보류합니다. ACK 전에는 FSM 추적 폴링을 시작하지 않습니다.
- 실행 중 T211은 500 ms, HOME의 T229는 1000 ms 주기로 예약합니다. Auto T211은
  이 조회와 합치고 Auto T221 및 사용자 읽기 조회는 같은 경로의 빈 시간에 수행합니다.
  전체 요청 간격은 최소 200 ms이며 응답 지연 시 실제 주기가 늘어납니다. 무한 큐는 없습니다.
  ※ 아래 스케줄링 경쟁 수정 이후에는 작업 전체에서 Auto 조회가 일시 정지됩니다.
- 전체 작업 제한은 HOME 540초, 나머지 60초입니다. 승인 대기 시간도 포함합니다.
  요청별 응답 Timeout은 기존 Connection 설정(기본 2초)을 사용합니다.
- **COMPLETED:** ACK 이후 명령별 T211 완료 조건 확인. Recovery의 완료는 진단 경로의
  종료만 의미하며, HOME/ARM 완료는 토크가 켜진 상태입니다.
- **FAILED:** 전송 조건 불충족, 펌웨어 명시적 거부, 새 FSM ERROR/FAULT_HOLD,
  새 operation FAILED 또는 관측한 작업의 INTERRUPTED. 토크 OFF/정지를 보장하지 않습니다.
- **UNKNOWN:** 응답/작업 Timeout, 연결 해제, 잘못된/예상하지 못한 ACK, 통신 예외 등으로
  최종 물리 상태를 확정할 수 없음. 자동 재전송하지 않습니다. 작업 전체 Timeout은 정상 UART를 유지하고 제어만 잠급니다. UART 응답 Timeout/프로토콜 이상은 지연 응답 오인을 막기 위해 통신 세션을 종료합니다.
- **CANCELLED:** 승인 대화상자에서 취소, 동작 명령 미전송.
- operation 결과는 펌웨어에 남는 이력입니다. 시작 전부터 동일하게 존재하는 FAILED는
  새 작업의 실패로 오인하지 않습니다. 특히 Recovery의 INIT 재검사는 과거 HOME/PARK
  FAILED를 지우지 않으므로 state 경로로 판정합니다. 새 실패나 ERROR는 그대로 실패 처리합니다.
- HOME 완료는 ACK 이후의 T211 완료와 새 T211/T229 RUNNING 증거, 또는 승인 후
  기준 상태에서 HOME 완료로의 변화와 ACK 이후 T211/T229 완료 일치(수신 간격 1초 이내)를
  요구합니다. T229 RUNNING보다 오래된 T211 완료는 사용하지 않습니다.
- 기준 상태부터 HOME/COMPLETED인데 새 진행을 관측하지 못하고 두 응답이 계속 완료이면
  ACK 후 2초의 관측 여유 뒤 UNKNOWN으로 종료합니다. 과거 완료를 성공으로 재사용하지 않습니다.
- 빠른 PARK는 승인 당시 ARMED에서 ACK 후 DISARMED/PARK/COMPLETED 및 토크 OFF 검증으로
  상태가 바뀐 증거를 사용할 수 있습니다. HOME BASE/FULL 구분은 응답이 아닌 전송 컨텍스트입니다.
- Manual 탭에서 FSM/operation, torque_off_verified, feedback_valid, T211 시각과
  freshness, 작업 시작/경과/결과/오류, HOME T229 전체 응답을 확인합니다.
  제어 상태 변화는 `[CONTROL]` 로그에도 기록합니다.

### ACK 상관관계의 한계

T210/T215/T217 ACK는 `{"ok":true,"status":"accepted"}`처럼 T가 없고,
T231 ACK만 T=231이 있습니다. GUI는 예상 ACK의 정확한 모양을 검사하며,
동작 대기 중 다른 JSON 또는 조회 중 늦은 ACK가 오면 세션을 종료합니다.
연결 종료/만료된 승인 재사용/임의 재시도를 허용하지 않지만 request_id와 부팅 epoch가
없어 **같은 모양의 지연·중복 ACK를 완전히 식별할 수는 없습니다**. 다른 송신 프로그램과
포트를 공유하지 마세요. 정상 UART의 UNKNOWN은 아래 재동기화 기능으로 조회할 수 있습니다. 통신 자체가 끊겼다면 재연결 후 재동기화가 필요합니다.

### 실기 테스트 체크리스트 (아직 수행하지 않음)

- [ ] 장비 지지, 동작 공간, 독립적인 비상 대응 수단을 갖춘 감독 환경 준비
- [ ] 포트 연결/종료/GUI 종료 시 동작 명령이 자동 전송되지 않는지 확인
- [ ] DISARMED → 승인 취소 / 승인 중 상태 변경 차단 / Servo ON → ARMED 확인
- [ ] Parking 진행 → DISARMED/PARK/COMPLETED/torque_off_verified 확인
- [ ] BASE_ONLY 및 PARK → ARM → FULL HOME의 실제 시작 조건과 단계별 T229 확인
- [ ] 기계적 지지 상태에서만 No Park OFF 경고·승인·물리 토크 해제 확인
- [ ] ERROR Recovery → INIT → DISARMED/BOOT_RECOVERY, 자동 OFF 없음 확인
- [ ] ACK 유실/USB 분리/작업 Timeout에서 UNKNOWN 및 재전송 없음 확인
- [ ] Auto 조회와 HOME 폴링을 함께 사용한 장시간 통신 부하/누락 검증

## 프로그램 구조 / 생성 파일

```text
gui/
  .gitignore
  main.py                         # QApplication 진입점
  requirements.txt
  README.md
  app/
    __init__.py
    protocol.py                   # 순수 Python framing/allowlist/schema/request gate
    serial_worker.py              # pyserial QThread, 제한된 mailbox, port scanner
    main_window.py                # 패널 조립, 조회 스케줄, 비동기 종료
    kinematics.py                 # T221 검증, pose 조립, stale 판정
    joint_mapper.py               # 펌웨어 raw7 → joint6 변환/유효성
    forward_kinematics.py          # 실제 링크 FK 및 추정 tool 프레임
    manual_control.py             # 승인/재검사/작업 FSM, 제한된 동작 목록 및 ACK
    widgets/
      __init__.py
      connection_panel.py
      command_panel.py
      status_panel.py
      servo_panel.py
      pose_view.py                # QPainter 3D 투영/시점 조작/관절 표
      manual_panel.py             # Manual Control 표시 및 기본 No 확인창
      log_panel.py
  tests/
    samples.py                    # 실제 main.cpp 형태의 설명용 샘플
    test_protocol.py              # 하드웨어/Qt 없이 실행 가능
    test_worker.py                # 가짜 serial + 실제 QThread
    test_kinematics.py             # 관절/FK/6축 변화/stale/잘못된 데이터
    test_cpp_kinematics.py         # 실제 펌웨어 C++와 수치/경계 비교
    firmware_pose_oracle.cpp       # 호스트 C++ 비교용 harness
    pose_3d_smoke.py               # 3D 렌더링/시점/표/INVALID 검사
    test_manual_control.py         # Mock 응답 기반 수동 제어 상태 전이
    manual_gui_smoke.py            # QApplication + QThread + FakeSerial 통합 검증
    gui_smoke.py                   # 화면 생성, 표시 갱신, 종료 검증
```

로컬 설치용 `.venv/`와 Python 캐시는 `gui/.gitignore`에서 제외합니다.
펌웨어 파일이나 루트 설정을 변경하지 않습니다.

## 테스트

```bash
cd gui
# 의존성 없는 프로토콜 테스트
python3 -m unittest discover -s tests -p test_protocol.py -v

# requirements 설치 후 전체 단위/Worker 테스트
.venv/bin/python -m unittest discover -s tests -v

# 헤드리스 Qt 실행 검증 (실제 그래픽 세션 검증을 대체하지 않음)
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/manual_gui_smoke.py

# 그래픽 세션에서 약 1.2초간 창을 열고 종료; 시리얼 연결 없음
.venv/bin/python tests/gui_smoke.py
```

2026-12-01 실제 수행 결과:

- Ubuntu 24.04, Python 3.12.3, PySide6 6.12.0, pyserial 3.5.
- 프로토콜 15개 + 가짜 serial Worker 6개 = **21개 통과**.
- 정상 T211/T221 및 나머지 5개 응답 형식, 모든 바이트 경계의 분할 수신,
  연속 메시지, 로그 혼합, 잘못된 JSON/UTF-8, 버퍼 한도, 연결 해제,
  Timeout, 단일 진행 요청, `accepted` 비완료 처리, 미허용 명령/우회 입력 차단 검증.
- Worker의 연결 직후 무전송, 조각 응답, 최종 write 경계의 차단,
  Timeout close, USB 분리 예외 모사, mailbox 제한 검증.
- Qt offscreen smoke **통과**.
- 실제 그래픽 세션의 xcb 창 실행·자동 종료 smoke **통과**.
- 실제 ESP32/UART 통신, 모터 하드웨어, 포트 개방 시 리셋 동작,
  장시간 자동 조회, 실제 USB 분리·재연결, 수동 UI 사용성 검증은 **미실시**.
  테스트 샘플은 측정 데이터가 아닙니다.

Pose View 추가 후 검증 (2026-12-01):

- 기존 21개 + pose 계산 테스트 8개 = **29개 통과**.
- HOME 샘플, ID 매핑, 방향·각도 변환, shoulder pair 평균·허용치 경계,
  선분 길이/회전, device age 포함 STALE 경계, 누락/잘못된 입력 및 설정 검증.
- 확장된 Qt offscreen smoke **통과**: T221 라우팅, 정상/STALE QPainter 렌더링,
  오류 응답과 연결 해제 시 그림 제거, 창 실행·종료 확인.
- 이번 Pose View 변경에 대한 실제 그래픽 세션 재검증 및 실기 자세 비교는 **미실시**.
  앞의 xcb 결과는 Pose View 추가 전 Phase 1 실행 결과입니다.

Phase 2 추가 후 검증 (2026-12-01):

- 기존 29개 + Manual Controller 18개 + 추가 Fake Serial Worker 5개 = **52개 통과**.
- Mock 응답으로 Servo ON, Parking 및 중복 차단, Parking → ARM → FULL HOME,
  Recovery → INIT → BOOT_RECOVERY, BOOT_RECOVERY에서 ON 차단, OFF 경고/완료,
  ACK 비완료, 연결 해제, 전체 Timeout/늦은 완료 UNKNOWN, 승인 후 상태 변경,
  만료된 T211, 과거 HOME 완료 오인 방지, 수동 JSON 우회 차단을 확인했습니다.
- 실제 QThread + Fake Serial로 동작 ACK 뒤 상태 조회, 만료 승인 write 차단,
  잘못된 응답/지연 ACK 시 세션 종료, ACK 유실 시 재전송 없음 검증.
- 기존 Pose/GUI offscreen smoke **통과**.
- 추가 Manual GUI offscreen 통합 smoke **통과**: 실제 버튼 승인 대화상자의 기본 No,
  승인 전후 T211 wire 순서, 승인된 T210 전송, ACK 뒤 완료 판정, No Park 위험 경고와
  취소, JSON 동작 명령 차단, 진행 중 USB 분리 모사 시 UNKNOWN, 자동 OFF 없음 확인.
- **실제 로봇 동작, UART 장비, Phase 2 그래픽 세션의 수동 사용성,
  장시간 동시 폴링, firmware 동작 시간/물리 토크/실제 PARK 위치는 미검증**입니다.
  위 실기 체크리스트는 수행 결과가 아닌 후속 검증 항목입니다.

## 확인된 펌웨어 프로토콜 문제 / 한계

1. 요청 ID/sequence와 장치 측 응답 시각이 없습니다. T 없는 일반 오류와
   `accepted`도 있어 요청 상관관계와 완료 판단에 제약이 있습니다.
2. T221에는 서보별 valid/통신 상태/시각이 없습니다. 전체 snapshot 성공 또는
   `raw_feedback_unavailable`과 가장 오래된 age만 제공하므로 개별 원인 진단이 불가능합니다.
3. T222 fault와 T230 scan은 이력입니다. `torque_state_current=false`를 무시해
   현재 토크 상태로 표시하면 안 됩니다.
4. `JSON_COMMUNICATION_PROTOCOL.md`의 이전 기준 설명은 현재 HOME gate와 실기 상태를
   완전히 반영하지 않습니다. 최신 문서와 현재 소스를 우선했습니다.
5. T214 PARK preview는 ID14=3071을 출력하지만 실제 `PARK_GOALS`는
   `3039 + PARK_ELBOW_OFFSET` (`PARK_ELBOW_OFFSET=-15`, 결과 3024)입니다.
   기존 문서에 알려진 불일치이며 이번 GUI는
   T214를 사용하지 않습니다. 펌웨어 수정은 하지 않았습니다.
6. JSON과 ESP-IDF/ROM 로그가 UART0을 공유합니다. 같은 행의 출력이 섞여 손상되면
   GUI는 오류로 기록하고 정상 응답을 기다리며, 임의로 JSON 일부를 복원하지 않습니다.

## 미구현 범위

무인 모터 동작/복구 자동화, 일반 MOVE, 캘리브레이션 실행, 반복 동작 시험,
ROS 연동, 플롯, 로그 파일 저장, 설정 영속화, 자동 재연결은 미구현입니다.
Phase 2는 승인된 수동 명령과 비동기 진단까지만 제공하며 정밀 제어기는 아닙니다.


## Phase 2 상태 관리 결함 수정

원래 `ManualController.response()`는 `progress_seen`을 완료의 필수 조건으로 삼았고,
T229는 저장 즉시 반환했습니다. 따라서 T211에서 RUNNING을 놓치면 정상 완료도 PENDING으로
남았습니다. 원래 HOME 제한은 540초로 무한은 아니었지만 이후 `MainWindow.tick()`이
UART를 끊었으므로 연결을 유지한 상태 재확인 경로가 없었습니다.
`finish()`는 phase만 DONE으로 바꾸고 작업 이름/기한/폴링 정보를 보존했습니다.

BASE/FULL 버튼의 lambda는 각 `name`을 기본 인자로 고정하며, `base -> cmd=1`,
`full -> cmd=2`입니다. 응답의 `operation=HOME`이 이름을 변경하는 코드는 없습니다.
따라서 실기 보고의 `Action: base`와 FULL 실행의 불일치는 제공된 응답만으로 원인을
확정할 수 없습니다. 해당 세션의 TX `T217,cmd` 로그가 필요합니다. 이번 회귀 검증은
작업 컨텍스트와 실제 wire의 cmd를 함께 확인합니다.

현재 모든 terminal 결과는 active name, deadline, 폴링 예약, baseline, ACK/진행 추적을
정리합니다. 화면의 Action은 별도 `last_name` 이력을 표시할 수 있지만 active 작업은 아닙니다.
UART `busy`와 `RequestGate.pending`은 별도 소유권입니다. 작업 종료만으로 임의 초기화하지
않고 실제 응답의 Worker idle 또는 통신 종료에 따라 정리합니다. 정상 완료 후에도 진행 중인
읽기 요청이 있으면 그 응답을 받은 뒤 다음 작업을 시작합니다.

### Refresh / Reconcile Status

- Manual 탭의 버튼은 읽기 전용 T211만 같은 스케줄러로 두 번 요청합니다(최소 500 ms 간격).
- UNKNOWN은 제어를 잠그지만 일반 조회/Auto T221/Pose 업데이트는 유지합니다.
- 두 응답의 state/operation/status/torque_off_verified/feedback_valid가 일치해야 합니다.
  ARMED는 feedback_valid=true, DISARMED는 torque_off_verified=true가 필요합니다.
  동작 RUNNING/과도 상태/불확실 상태에서는 잠금을 유지합니다.
- ERROR/BOOT_RECOVERY 동기화는 상태를 안다는 의미일 뿐 안전/토크 OFF 판정이 아닙니다.
  새 명령은 기존 상태별 허용 조건과 사용자 승인 전후 T211 재검사를 다시 거칩니다.
- 과거 UNKNOWN 결과를 COMPLETED로 덮어쓰거나 Parking 성공 이력을 만들지 않습니다.
- 최신 T211이 없거나 제어 잠금이 있으면 동작 버튼은 비활성화합니다. 초기 연결 후에도
  Refresh 또는 일반 T211 조회로 상태를 확인하세요.
- 실제 USB/시리얼 오류나 ACK 유실로 UART 요청의 상관관계가 불확실하면 Worker는 기존처럼
  연결을 종료합니다. 이 경우 물리 연결 복구가 필요하며 소프트웨어만으로 통신을 보장하지 않습니다.

회귀 실행:

```bash
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/lifecycle_gui_smoke.py
```

새 테스트 파일: `tests/test_manual_regression.py`, `tests/lifecycle_gui_smoke.py`.
기존 reconnect 테스트는 UNKNOWN 이후 명시적 재동기화를 요구하는 정책에 맞춰 갱신했습니다.
실제 ESP32 동작 검증은 수행하지 않았습니다.

상태 관리 수정 후 실제 수행 결과: 단위/Mock/Worker **60개 통과**, 기존 GUI/Pose,
Manual GUI, Lifecycle GUI의 **offscreen smoke 3개 통과**. Lifecycle 검증은 Auto T221 중
연속 PARK/HOME, RUNNING 미관측 완료, 완료 후 버튼 활성화, 작업 Timeout 이후
연결 유지 및 재동기화를 포함합니다. 하드웨어 실기 PASS를 의미하지 않습니다.


## 3D 재설계 검증 (2026-12-01)

위 Phase 1/2 및 2D 결과는 이전 단계의 기록입니다. 이번 버전은 기존 HOME-relative
테스트를 펌웨어 규칙 테스트로 대체했으며 전체 단위/Mock/Worker **67개 통과**입니다.
C++ 테스트는 g++로 변경하지 않은 `main/joint_mapper.cpp`, `main/arm_kinematics.cpp`를
임시 디렉터리에 컴파일합니다(g++가 없으면 명시적으로 SKIP).
4개 정상 자세, 150개 고정 seed 정상 자세, 137개 경계/coupling 입력 및 음수 tolerance를
비교했습니다. raw→joint float32 값과 유효/무효 판정은 동일했습니다.

| 입력 ID11..17 | Python xyz mm | C++ xyz mm | 최대 좌표 차이 mm |
|---|---|---|---:|
| 2043,1703,2386,2927,1549,2048,2046 (HOME) | 175.787211,1.078630,90.595737 | 175.787211,1.078630,90.595737 | 2.85e-14 |
| 2047,2047,2047,2048,2047,2047,2047 | 346.159999,0,223.129986 | 346.159999,0,223.129986 | 0 |
| 1800,2200,1894,2000,2200,1900,1800 | 353.041180,140.556279,121.365402 | 353.041180,140.556279,121.365402 | 5.69e-14 |
| 2400,1700,2394,2700,1700,2400,2600 | 177.230850,-106.597964,151.509148 | 177.230850,-106.597964,151.509148 | 2.85e-14 |

Qt offscreen smoke **4개 통과**: 기존 GUI, Manual GUI/FakeSerial, Lifecycle/Auto T221,
새 3D 시점 회전·휠 확대·복귀·관절 표·STALE·FK 무효/결측 렌더링.
Manual Control/main window/worker/protocol 파일은 이번 변경 전 SHA256과 동일합니다.

```bash
cd gui
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/manual_gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/lifecycle_gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/pose_3d_smoke.py
```

이번 3D 버전의 실제 그래픽 세션, ESP32 UART 및 실물 자세 비교는 **미실시**입니다.
후속 실기 검증: 각 축 방향/영점, 실제 링크 원점/베이스 높이, roll 프레임,
gripper 개폐 방향·폭, HOME와 다른 자세의 xyz, 장시간 T221 freshness/시점 사용성.
수치 비교는 현재 펌웨어 계산과의 동등성 검증이며 물리 정확도 PASS가 아닙니다.


## 실기 보고 후 상태 캐시 / Pose 진단 개선

### 확인된 원인과 재현 범위

일반 T211, Auto T211, 제어/Refresh 조회는 모두 Worker의 `response_timed` →
`MainWindow.handle_response()` → `ManualController.response()`로 전달됩니다.
수동 조회만 캐시를 무시하는 분기는 없었습니다. IDLE + ARMED에서 정상 T211을
받으면 기존 코드도 1초 동안 허용되는 버튼을 활성화했습니다. 1초 뒤에는 freshness
정책에 의해 다시 차단되며, Auto T211 기본 주기였던 1000 ms는 지연 여유가 없었습니다.
HOME/COMPLETED 이력 자체는 IDLE 상태의 Parking/BASE_ONLY/OFF를 차단하지 않습니다.
실기 화면만으로 “정상 T211 수신 직후에도 IDLE인데 계속 비활성”의 원인은 확정할 수 없습니다.

별도로 다음 결함을 수정 전 테스트에서 재현했습니다:

- `ManualController.response()`가 작업 Timeout을 먼저 감지하면 조기 반환하여,
  **정상 T211임에도 상태/수신 시각을 갱신하지 않았습니다**.
- 실패 T211 응답은 이전 캐시의 freshness를 무효화하지 않았습니다.
- Status 요약에는 T229 등의 값이 섞일 수 있어 Manual Control의 T211 기준과 달랐습니다.

제공된 실기 T221 `[2042,1697,2398,2942,1555,2048,2044]`는 수정 전에도 mapper/FK에
통과했습니다. Shoulder는 약 −30.761717°, pair 합은 4095(기준 4094와 오차 1),
xyz는 약 `(171.714799, 1.317062, 84.458335)` mm입니다. 이 데이터로
`Shoulder feedback outside firmware range`가 발생하지 않습니다. 해당 메시지는
다른 범위 밖 ID12 입력을 받은 경로에서만 만들어집니다. Auto T221 OFF는 조회를 하지
않는다는 뜻이며 범위 오류를 생성하지 않습니다. 당시 오류를 만든 원본 RX 로그 없이는
다른 입력/세션/실행 버전의 차이까지 확정할 수 없습니다.

기존 `PoseView.invalidate()`는 변환 실패도 수신 시각을 지우고 STALE과 함께 표시했습니다.
따라서 이전 오류가 남은 상태를 미수신/새 오류와 구분하기 어려웠습니다. 이번 수정은
mapper의 부호·중심·범위·FK 공식을 완화하지 않고 이 진단 상태 구분을 고쳤습니다.

### 수정 후 동작

- 모든 정상 T211은 작업 단계와 별개로 캐시/Worker 수신 monotonic 시각을 갱신합니다.
  같은 응답에서 Timeout이 나도 결과 UNKNOWN과 현재 상태 캐시는 별도로 유지됩니다.
- 실패 T211은 캐시와 freshness를 무효화합니다. Status와 Manual 요약은 동일한 T211을
  기준으로 하며 수신 시 즉시 버튼을 재평가합니다. T229는 HOME 추적과 상세 탭에 남습니다.
- STALE → 정상 T211 → FRESH이면 해당 상태의 허용 버튼만 활성화됩니다.
  1초 freshness, 승인 전후 새 T211, ACK/완료 구분, 이전 HOME 완료 오인 방지는 유지합니다.
- UNKNOWN → 일반 T211은 캐시만 갱신합니다. UNKNOWN 잠금은 Refresh / Reconcile의
  두 번 안정 상태 검증 후 해제합니다. 과거 UNKNOWN 결과를 성공으로 바꾸지 않습니다.
- Manual 탭의 Auto T211은 Command의 동일 체크박스/스케줄러를 공유합니다.
  기본 OFF와 연결 시 무전송을 유지합니다. 기본 주기는 500 ms로 조정했으며,
  느린 응답이나 긴 주기를 선택하면 여전히 STALE로 차단됩니다. 자동 OFF/Recovery는 없습니다.
- Manual 상태는 행별로 정리하고 스크롤을 추가했습니다. 버튼 옆에는 현재 차단 이유가
  표시됩니다. Pose/로그는 세로 splitter로 크기를 조정할 수 있습니다.

Pose 표시 상태:

| 상태 | 의미 / 다음 정상 T221 수신 |
|---|---|
| WAITING_FOR_FEEDBACK | 미수신, 연결 종료, 성공 스냅샷 없음. 관절값 생성하지 않음 |
| FRESH | mapper/FK 유효, freshness 이내 |
| STALE | 마지막 유효 모델을 회색 표시; 새 정상 T221에서 FRESH로 복구 |
| INVALID_ENCODER | raw 형식/범위/관절 피드백 범위 오류; 그림 제거 |
| INVALID_SHOULDER_COUPLING | ID12+ID13 관계 실패; 그림 제거 |
| INVALID_FEEDBACK | age 등 스냅샷 메타데이터 오류 |
| FK_FAILED | feedback 변환은 성공했으나 FK admission 실패; 각도 표만 유지 |
| RENDER_ERROR | QPainter 경로 예외; encoder/FK 오류와 분리 |

실제 T221 수신 시에는 변환 실패라도 Last T221을 남깁니다. 초기 미수신이나 연결 종료는
`—`로 표시합니다. 오류 분류는 시간이 지나도 STALE로 덮어쓰지 않으며 새 정상 샘플에서
모델·관절 표·수신 시각을 갱신하고 오류를 해제합니다. 범위 오류는 해당 ID12 raw와
계산 각도도 표시합니다. 원본 수신 JSON은 기존 RX 로그에서 확인할 수 있습니다.

### 검증 결과 / 실기 확인

수정 전 추가 테스트 4개 중 캐시 관련 **2개 실패**를 확인했고 수정 후 통과했습니다.
전체 단위/Mock/Worker **72개 통과**, offscreen smoke **5개 통과**:
기존 GUI, Manual/FakeSerial, Lifecycle/Auto T221, 3D 조작, 새 실기 보고 회귀입니다.
`test_cpp_kinematics.py`는 제공된 실기 샘플도 실제 C++ mapper/FK와 비교합니다.
`field_gui_smoke.py`는 두 정상 샘플에 대해 3개 링크가 그려지고 축/그리드와 다른
팔 색상의 실제 픽셀이 생성되는지 검사합니다. 단순 빈 화면 생성만으로 통과시키지 않습니다.
실제 T211 버튼 경로, 즉시 버튼 재평가, STALE 차단, UNKNOWN/Reconcile, T229 요약
덮어쓰기 방지, Auto T221 중 T211 반영 및 오류 종류/정상 수신 복구도 검사했습니다.

추가 실행:

```bash
cd gui
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/field_gui_smoke.py
```

이번 변경의 실제 ESP32/UART 및 데스크톱 수동 조작은 **미실시**입니다. 다음을 확인하세요:

- [ ] 수동 T211 직후 Manual age/FRESH와 버튼 차단 이유, Auto T211 500 ms 시 유지 여부
- [ ] UNKNOWN에서 Reconcile 두 조회 후 상태별 버튼 복구(과거 결과는 UNKNOWN 유지)
- [ ] 수동 T221 및 Auto T221에서 실제 raw/시각/와이어프레임 갱신
- [ ] Auto OFF 후 STALE 회색 표시, 새 조회 후 복구
- [ ] 범위 오류가 다시 발생하면 해당 시각의 전체 RX JSON과 GUI 오류 raw 값을 함께 확인
- [ ] 장시간 동시 조회, 좁은 화면의 스크롤/splitter 사용성, 실제 자세와 표시 비교

펌웨어/설정은 변경하지 않았으며 commit/push하지 않았습니다.


## T211 2000 ms freshness / Parking 경계 진단

현재 Manual Control 표시·버튼 활성화의 freshness는 **0..2000 ms (포함)**이며
2000 ms를 초과하면 STALE입니다. 조회 주기 기본/권장은 **500 ms**로 별개입니다.
Manual 탭은 Auto T211 ON/OFF, 마지막 Worker 수신 후 경과(ms), freshness 기준(ms),
각 버튼 차단 이유를 표시합니다. Auto OFF에서도 상단 수동 T211이 같은 캐시를 갱신합니다.
이전 절의 1초 화면 freshness 설명은 이 변경으로 대체됩니다.

실제 write 승인 유효시간은 기존 **1000 ms**를 유지하며 승인 전후 새 T211을 조회합니다.
READY 이후 지연으로 1000 ms가 지나면 화면 캐시가 아직 FRESH여도 전송을 거절합니다.
Worker도 승인 만료를 재검사합니다. 통신 failure 신호에서 즉시 연결/캐시/버튼을
무효화하며 포트 close 완료를 기다리지 않습니다. 연결 해제 역시 즉시 차단합니다.
UNKNOWN 재동기화, 과거 HOME/PARK 완료 오인 방지 및 자동 OFF 금지는 유지합니다.

Parking 샘플 `[2046,1022,3075,3031,2051,2048,2044]`는 모두 0..4095이며
Shoulder coupling 오차는 3 counts입니다. 그러나 raw-derived Shoulder
−90.087891°는 float32 저장 후 펌웨어의 엄격한 경계 비교에서 거부됩니다.
`joint_mapper.py`와 엄격한 `forward()` 검사는 **변경/완화하지 않았습니다**.
실제 C++ mapper와의 비교에서도 이 샘플의 거부를 확인합니다.

Pose View만 다음을 추가했습니다:

- 물리 raw 범위/형식 위반은 INVALID_ENCODER, coupling 위반은
  INVALID_SHOULDER_COUPLING으로 계속 차단합니다.
- 물리 범위와 coupling은 정상이나 mapper 관절 범위를 벗어나면
  JOINT_RANGE_WARNING과 raw-derived 각도를 표시합니다. mapper_valid=false이며
  제어용 FK(`fk`)는 None입니다. 유효한 제어 좌표나 안전 판정이 아닙니다.
- Shoulder가 ±90°를 초과한 양이 최대 **4 counts (0.3515625°)** 이내이고
  나머지 관절이 기존 FK 범위에 들어갈 때만 별도 `diagnostic_fk`를 계산합니다.
  이 수치는 GUI 표시용 정책이며 펌웨어 허용오차가 아닙니다.
- 계산에 원본 각도를 그대로 사용하고 클리핑하지 않습니다. 주황색 모델,
  RAW-DERIVED ONLY 경고, 각도 표 접미사로 구분합니다. 제어용 xyz는 unavailable입니다.
  더 큰 범위 초과는 raw-derived 표만 보이고 모델은 그리지 않습니다.
- 진단 그림도 오래되면 회색/STALE이며 경계 경고를 유지합니다. 정상 샘플 수신 시
  정상 표시로 돌아갑니다. MOVE/동작 승인/안전 판단에 이 데이터를 사용하지 않습니다.

변경 파일: `manual_control.py`, `main_window.py`, `widgets/manual_panel.py`,
`kinematics.py`, `forward_kinematics.py`, `widgets/pose_view.py`, 이 README.
테스트: 새 `test_parking_diagnostics.py`, 갱신한 `test_field_regression.py`,
`test_cpp_kinematics.py`, `field_gui_smoke.py`.

검증: 전체 단위/Mock/Worker **76개 통과**, offscreen smoke **5개 통과**.
0/1/1.999/2초 FRESH와 2.001초 STALE, 수동 재조회, 승인 전후 재검사와
1초 전송 승인 만료, failure 시 즉시 버튼 차단, Parking strict 거부 및
unclipped 진단 모델을 검사했습니다. Parking 모델은 실제 주황색 팔 픽셀과
3개 링크 렌더링을 검사하며, coupling/물리 범위 위반은 계속 거부합니다.
기존 Auto T221 동시 조회·HOME/PARK 연속 동작 회귀도 포함합니다.

실제 ESP32/UART 및 물리 자세 정확도는 **미검증**입니다. 실기에서는 T211 age와
2000 ms 전후 버튼 상태, Auto OFF의 수동 갱신, Parking 주황색 경고/정상 복귀,
연결 장애 시 차단을 확인해야 합니다. 펌웨어 수정 및 commit/push는 하지 않았습니다.


## Auto Polling / Manual Control 스케줄링 경쟁 수정

### 실제 원인

`ManualPanel.refresh()`는 최신 상태/작업 유무로 버튼을 활성화하지만 UART busy는
차단 조건이 아니었습니다. 반면 `MainWindow.start_action()`은 `self.busy`이면
즉시 예외로 거절했습니다. Auto T211/T221이 진행 중인 순간 클릭하면 **사전검사 이전에
요청이 거절**되었고 오류는 Log에만 기록되었습니다. 따라서 응답 사이의 짧은 틈에
클릭할 때까지 여러 번 누르게 되었습니다. 승인 이후의 동작이 중복 전송되는 문제가
아니며, Worker는 이미 RequestGate와 한 칸 mailbox로 단일 트랜잭션을 유지했습니다.

### 현재 요청 순서

1. 클릭을 CONTROL_CLICK에 기록하고 수동 작업 컨텍스트를 즉시 접수합니다.
2. 작업 active 상태로 중복 클릭을 막고 Auto 조회 신규 등록을 정지합니다.
3. 기존 busy 트랜잭션은 정상 응답/실패까지 기다립니다. pending/busy를 임의로
   지우지 않으며 이미 보낸 T211/T221의 응답은 캐시/패널에 정상 반영합니다.
4. Worker idle 이후 새 T211 사전검사 → 명시적 승인 → 새 T211 재검증을 수행합니다.
   기존 자동 T211 응답은 캐시에는 반영하되 새 사전검사 응답으로 사용하지 않습니다.
5. 조건이 유지되면 동작 envelope를 한 번 제출합니다. Worker의 승인 만료 검사,
   중복 envelope 거절, ACK 검사 및 FSM 완료 판정은 유지합니다.
6. 실행 중 T211/T229 상태 확인이 우선합니다. **작업 전체에서 Auto T211/T221은
   일시 정지**하며 작업 완료/실패/취소/UNKNOWN 이후 설정된 조회를 재개합니다.
   따라서 긴 HOME 중 Pose가 STALE로 보일 수 있으며 이는 의도된 정책입니다.
7. idle의 자동 조회는 **due T211 → due T221** 순입니다. 각 명령의 다음 기한만
   저장하며 밀린 요청의 큐/재생은 없습니다. 승인 대기에서도 자동 조회를 누적하지 않습니다.

전체 우선순위는 현재 UART 트랜잭션 → 수동 사전검사/명령 → 수동 FSM 조회 →
Auto T211 → Auto T221입니다. 모든 I/O는 기존 하나의 SerialWorker가 담당합니다.
실행 중 일반 JSON 조회도 보류하고 제어 스케줄러만 조회를 보냅니다.
연결 종료/통신 Timeout은 기존 정책대로 Auto OFF입니다. 정상 UART에서의 작업 전체
Timeout은 UNKNOWN으로 종료하고 Auto 조회를 재개하되 제어 잠금은 Reconcile까지 유지합니다.

### 즉시 표시와 관측 로그

Manual 패널 상단에 접수/접수 거부 이유를 즉시 표시합니다. 다른 작업/재동기화/UNKNOWN/
연결 해제의 거절 이유를 구분합니다. busy는 이제 접수 거절 사유가 아닌 기존 응답 대기 상태입니다.
화면 단계는 PRECHECK, WAITING_APPROVAL, VERIFYING_STATE, SENDING, RUNNING
(ACK_ACCEPTED), terminal 결과로 표시하며 내부 FSM의 의미는 유지합니다.

`SerialWorker.action_written`은 실제 `port.write()`가 전체 길이를 반환한 뒤에만 발생합니다.
SERIAL_WRITTEN 로그/표시에는 클릭→write 경과(ms)가 포함되며 이 시간은 기존 응답 대기,
조회, 사용자 승인 대기, 최소 요청 간격까지 포함합니다. write 성공은 ACK/물리 완료가 아닙니다.
TX JSON은 기존 로그에도 남습니다. ACK_ACCEPTED 이후에도 실제 FSM 완료를 기다리며,
불확실한 ACK/Timeout/연결 장애는 UNKNOWN으로 표시하고 임의 재전송하지 않습니다.

### 검증과 파일

변경: `app/main_window.py`, `app/manual_control.py`, `app/serial_worker.py`,
`app/widgets/manual_panel.py`, 이 README.
테스트: 새 `tests/scheduler_gui_smoke.py`, 갱신한 `tests/lifecycle_gui_smoke.py`,
`tests/test_parking_diagnostics.py`, `tests/test_manual_regression.py`.

- 전체 단위/Mock/Worker **78개 통과**.
- Qt offscreen smoke **6개 통과** (기존 5개 + scheduler/FakeSerial).
- scheduler smoke는 수동으로 진행시킨 실제 Qt 스케줄러와 실제 QThread/FakeSerial로
  Auto T211/T221, busy 중 버튼 클릭, 즉시 접수/중복 거절, 현재 응답 보존, 새 사전검사,
  승인 대기 무전송, 승인 후 재검증, T210 단일 전송, 실제 write 관측, 실행 중 Auto 정지,
  종료/Timeout 후 재개, UNKNOWN 잠금 및 연결 해제를 확인합니다.
- Lifecycle smoke는 Parking → ARM → FULL HOME 연속 동작과 각 종료 후 Auto T221 재개를
  확인합니다. 이전 “실행 중 Auto T221 허용” 기대는 새로운 정책으로 대체했습니다.
- 새 Parking raw `[2047,1020,3077,3035,2041,2048,2044]`는 coupling 오차 3 counts,
  JOINT_RANGE_WARNING/diagnostic_fk 유효, 엄격 mapper/FK 무효를 확인했습니다.
  mapper 범위나 진단 모델 계산은 이번 작업에서 변경하지 않았습니다.

```bash
cd gui
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/scheduler_gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/lifecycle_gui_smoke.py
```

실제 ESP32/UART 재검증은 **미실시**입니다. 실기에서는 Auto 둘 다 ON 상태에서 한 번
클릭 접수, 승인 전후 TX 순서 및 동작 JSON 1회, 작업 종료 후 자동 조회 복귀,
클릭→write 지연(승인 대기 포함), 통신 장애 시 UNKNOWN을 확인해야 합니다.
펌웨어 수정과 commit/push는 하지 않았습니다.


## HOME/PARK 실행 중 Snapshot 갱신 및 HOME 실패 진단

**현재 정책은 이 절이 우선합니다.** 이전 스케줄링 수정의 “작업 전체에서 Auto T221
중지”는 명령 준비/승인/전송/ACK 대기에만 적용하도록 변경했습니다.

### 펌웨어 확인 결과

`MotorInterface::GetRawEncoderSnapshot()`은 이미 게시된 frame을 읽어
`ValidateFeedback()`와 raw 0..4095 범위를 확인합니다. 새 ST3215 UART 읽기를
발행하지 않습니다. `CommComplete()`가 7개 응답 검증 후 Snapshot을 게시합니다.
`ValidateFeedback()`는 각 motor.valid와 0..30000 us age를 요구합니다.
**30 ms 기준 및 펌웨어는 변경하지 않았습니다.**

T221의 `raw_feedback_unavailable`는 Snapshot 미제공/유효성/age/raw 검사 실패를
합쳐 보고하므로 단독으로 모터 통신 고장을 확정할 수 없습니다. HOME/PARK FSM도
진입·단계 전환·최종 확인 등에서 피드백 검사나 parameter transaction을 수행하고,
독립적으로 ERROR에 진입할 수 있습니다. 따라서 T221 조회 실패와 HOME FAILED가
같이 관측되었다는 사실만으로 인과관계를 판정하지 않습니다.
T211은 FSM/operation, T222는 정책과 latched fault, T229는 HOME progress/targets를
읽습니다. 특히 ERROR에서 phase/stage/fault/targets는 과거 기록일 수 있습니다.

### 세 단계의 스케줄링

- **준비/승인/재검증/명령 ACK 대기:** Auto T211/T221 신규 등록을 보류합니다.
  현재 진행 중인 응답은 보존하며, 승인 전후 새 T211과 단일 동작 전송을 유지합니다.
- **ACK 이후 RUNNING:** Manual T211(500 ms) / HOME T229(1000 ms)가 우선입니다.
  Auto T221이 ON이면 빈 슬롯에서만 진단 T221을 허용합니다. 기본 500 ms,
  실행 중 최소 500 ms이고 더 긴 사용자 조회 주기는 존중합니다.
  Auto OFF면 자동 진단 조회도 보내지 않습니다. busy이면 건너뛰고 누적하지 않습니다.
  T221 등록 실패만으로 작업을 실패 처리하지 않으며 등록 재시도 큐도 만들지 않습니다.
- **종료:** 연결이 유지되면 최신 T211을 한 번 재조회하고 일반 Auto 설정으로 복귀합니다.
  HOME FAILED이면 아래 세 조회를 먼저 수집합니다. 사용자 제어/상태 재동기화가
  시작되면 그 경로가 우선이고, 진단 수집은 빈 슬롯에서 이어갑니다.

한 Worker, 하나의 outstanding 요청, 최소 UART 요청 간격 200 ms는 유지합니다.
T221 실패 응답은 정상적으로 완료된 조회 트랜잭션입니다. 반면 UART Timeout/USB 분리/
잘못된 ACK는 기존대로 UNKNOWN과 연결 종료를 유발합니다. 조회 실패를 통신 단절과
혼동하지 않습니다. 자동 동작 재전송, Torque OFF, Recovery는 추가하지 않았습니다.

### 표시와 Snapshot 실패

정확한 `raw_feedback_unavailable` 응답을 받으면:

- 마지막 정상 T221 위치/속도/수신 시각을 보존합니다. Pose와 Servo Feedback 모두
  이전 Snapshot임을 표시하며 모델을 즉시 회색 처리합니다.
- 미수신이면 WAITING_FOR_FEEDBACK을 유지하며 임의 관절값을 만들지 않습니다.
- 상태가 정상이었다면 STALE로 바뀝니다. JOINT_RANGE_WARNING/FK_FAILED 등 기존
  유효성 경고는 유지하고 별도 age 상태에 STALE를 표시합니다.
- 다음 정상 T221은 모델/표/성공 시각을 갱신하고 오류를 해제합니다. 이미 오래된
  age를 가진 데이터라면 다시 STALE이므로 무조건 FRESH를 만들지는 않습니다.
- 연결 해제는 모델과 캐시를 지웁니다. 구조/encoder/coupling 오류는 별도 INVALID
  상태로 모델을 제거하며, Snapshot unavailable와 동일하게 취급하지 않습니다.

Pose 화면에는 Last valid T221 시각, 마지막 요청 SUCCESS/FAILED 및 이유,
`oldest_age_us + 호스트 경과시간`으로 계산한 Snapshot age, 이전/최근 Snapshot 구분,
T211 FSM/phase와 freshness 및 마지막 T229 stage를 표시합니다. 2초 GUI 표시 기준은
펌웨어의 30 ms 기준을 대체하지 않으며 현재 물리 자세 보장이 아닙니다.

Parking 예 `[2047,1022,3075,3031,2048,2048,2044]`의 raw-derived 모델은 유지합니다.
JOINT_RANGE_WARNING은 제어 유효성 경고이며, Snapshot 실패와 coupling 오류와는
별개입니다. 엄격한 JointMapper/제어 FK/MOVE 허용 기준은 바꾸지 않았습니다.

### HOME FAILED 수집

`app/diagnostics.py`는 HOME BASE_ONLY/FULL 작업의 FAILED terminal을 한 번 감지하여
T211 → T222 → T229를 각 한 번씩 읽습니다. 제어 명령을 보내지 않습니다.
성공/취소/UNKNOWN 등 다른 terminal은 연결 유지 시 T211만 재조회하며 결과를
COMPLETED로 바꾸거나 UNKNOWN 제어 잠금을 해제하지 않습니다.

`[HOME_DIAGNOSTIC]` JSON 로그에 다음을 기록합니다:

- 호스트 실패 관측 시각, 작업/결과/메시지
- 실패 관측 시 T211(operation_status 포함), 마지막 T229(phase/stage 포함)와 수신 시각
- 마지막 성공 T221 원본·수신 시각·oldest_age_us, 실패 관측 시 추정 Snapshot age
- 수집된 T211/T222/T229 원본과 각 수신 시각
- 수신된 최근 ESP-IDF ERROR 최대 50개(ANSI 색상 코드 제거 후 E(...) / ERROR 식별)
- PENDING / COLLECTED / INCOMPLETE 수집 상태 및 과거 기록·비원자적 조회 주의 문구

조회가 firmware 오류를 반환하면 그 오류도 원본으로 기록합니다. 연결 장애나 등록
실패로 수집이 중단되면 INCOMPLETE로 남기고 자동 재시도하지 않습니다.
수집 중 새 오류는 수집 완료 보고에 반영하며 이후 오류도 기존 ESP-IDF 로그에 남습니다.
로그는 기존 3000행 메모리 제한이며 파일 자동 저장 기능은 없습니다.
수집된 값은 한 시점의 원자적 Snapshot이 아니며 원인을 자동으로 단정하지 않습니다.

### 변경 및 검증

변경: `app/main_window.py`, `app/widgets/manual_panel.py`, `app/widgets/pose_view.py`,
`app/widgets/servo_panel.py`, 이 README. 추가: `app/diagnostics.py`.
테스트 추가: `tests/test_diagnostics.py`, `tests/motion_diagnostics_smoke.py`.
기존 `tests/gui_smoke.py`, `tests/scheduler_gui_smoke.py`의 기대 동작을 현재 정책에 맞췄습니다.

전체 단위/Mock/Worker **82개 통과**, Qt offscreen **7개 통과**.
새 FakeSerial 시나리오는 PARK → ARM → FULL HOME에서 다음을 검증했습니다:

- T211/T229 우선, ACK 중 조회 차단, ACK 후 낮은 우선순위 T221
- unavailable 후 같은 모델 객체/성공 시각 유지, 회색 팔 선분 렌더링, 정상 응답 복귀
- Snapshot 없이 WAITING, JOINT_RANGE_WARNING 모델과 STALE의 동시 표시
- T221 제출 불가 시 작업 유지, T221 실패만으로 HOME 실패를 만들지 않음
- 실제 FSM ERROR/HOME/FAILED에서만 종료, 읽기 전용 fault 수집과 원본 로그
- terminal 이후 T211 재조회 및 Auto 복귀, 제어 명령 재전송 없음

기존 ACK 혼동/지연 응답, 통신 장애 UNKNOWN, 승인 재검사, 단일 write, 연속 PARK/HOME,
3D 조작 및 엄격 C++ mapper/FK 비교 회귀도 통과했습니다.

```bash
cd gui
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/motion_diagnostics_smoke.py
```

실제 ESP32/모터 동작과 HOME 실패 원인 검증은 **미실시**입니다. 실기 재검증 항목은
HOME/PARK 중 낮은 우선순위 T221의 실제 갱신 빈도, unavailable 빈도와 단계별 상관관계,
마지막 자세 회색 표시/복귀, 실패 당시 T211/T222/T229와 ESP-IDF 오류 로그 수집입니다.
이 결과는 물리 동작 PASS나 T221와 HOME 실패의 인과관계 입증이 아닙니다.


## Phase 2 Error / Fault Monitor 및 Stop / Safety

### 현재 스케줄링

수동 작업의 T211(500 ms)/HOME T229(1000 ms)는 `ManualController`가 소유하고,
Auto T211/T221 기한은 `MainWindow`가 별도로 관리합니다. 기존 승인 전후 T211,
ACK 중 조회 차단, ACK 이후 낮은 우선순위 T221 및 단일 UART 요청 원칙을 유지합니다.
작업 terminal은 한 번 확정한 결과를 보존하고 작업용 deadline/next_poll/name을
정리합니다. terminal 진단/최신 T211 조회 후 일반 Auto 모니터링으로 돌아갑니다.

일반 idle Auto T211/T221은 **최소 1000 ms** 간격으로 변경했습니다. 사용자가 더 긴
주기를 선택하면 그 값을 사용합니다. 실행 중 T221은 최소 500 ms이고 FSM 조회보다
낮은 우선순위입니다. GUI freshness 2000 ms 및 write 승인 1000 ms는 별도 기준입니다.
Auto 기본 OFF와 연결 직후 무전송은 유지합니다. ERROR/FAULT_HOLD라도 Auto를 켠
명령은 계속 조회하며 상태 때문에 자동 감시에서 제외하지 않습니다. Auto OFF라면
사용자가 수동 조회하거나 감시를 켜야 합니다.

### Error / Fault 탭

현재 T211 FSM/operation/status, 연결·freshness, 최초/최근 사건 시각, 최근 ESP-IDF
ERROR, 복구/검토 필요 여부를 표시합니다. 상세 영역에는 이전 정상 T211, 현재 T211,
마지막 HOME phase/stage(T229), torque_off_verified, 마지막 유효 T221과 수신 시각,
읽기 전용 진단 원본을 보존합니다. 오래된 상태에서 복구 불필요/정지 성공을 추정하지 않습니다.

FSM ERROR, FAULT_HOLD, HOME_FAILED, PARK_FAILED, UART_TIMEOUT/UART_FAILURE,
COMMAND_REJECTED, RAW_FEEDBACK_UNAVAILABLE, DISCONNECTED를 별도 사건으로 기록합니다.
같은 latched FSM/FAILED 응답은 반복 조회마다 새 사건으로 만들지 않으며, 정상 상태로
돌아갔다가 다시 진입하면 새 사건으로 기록합니다. 첫 사건 시각과 마지막 새 사건 시각을
표시합니다. ESP-IDF ERROR는 수신된 경우에만 기록하고 없는 메시지를 생성하지 않습니다.

메인 화면에는 FSM fault/FAILED 경고 배너를 표시합니다. 수동 작업 중이 아니어도 새
ERROR/FAULT_HOLD 또는 HOME/PARK FAILED 관측 시 T211/T222/T229를 읽기 전용으로
수집합니다. 이미 수집 중이면 합쳐 처리하며 UART 요청을 중복 등록하지 않습니다.
최신 진단 보고는 상세 영역에, 완료된 진단 보고는 이력에 남습니다. ERROR의 phase,
target/fault 및 이전 Snapshot은 과거 기록일 수 있고 여러 조회는 원자적이지 않습니다.

사건 이력은 메모리상 최근 **200개**, 기존 텍스트 로그는 최근 3000행입니다.
연결 해제 뒤에도 이력/마지막 Snapshot을 역사적 정보로 보존하며 현재 상태는 UNKNOWN으로
바뀝니다. 앱 재시작 후 영속화는 하지 않습니다. 자동 Recovery나 Servo OFF는 없습니다.
T221 unavailable는 Snapshot 가용성 사건이며 FSM ERROR나 HOME 실패로 추론하지 않습니다.

### Stop / Safety 영역

Manual 탭 상단에 빨간색 **STOP — NOT AVAILABLE** 버튼을 배치했습니다.
`NOT AVAILABLE — Firmware support required` 상태로 항상 비활성이고 송신 핸들러가
없습니다. Last Stop request는 —, Accepted는 NOT REQUESTED, Actual stop은
NOT VERIFIED입니다. 연결 해제나 ERROR에서도 물리적 정지 완료로 바꾸지 않습니다.
Torque OFF는 fresh T211의 verified snapshot이 있을 때만 그 사실을 표시하고,
그 외에는 UNKNOWN / may remain ON입니다. 실제 현재 토크의 안전 보장은 아닙니다.

T0/T215/T210 cmd=0은 STOP 버튼에 연결하지 않았습니다. 기존 명시적 승인 경로의
T215 No Park OFF는 그대로 별도 위험 명령입니다. 일반 JSON 입력으로 우회할 수 없습니다.
**HOME Hold Abort (Experimental)**도 비활성입니다. HOMING과 historical ID13 ON만으로
현재 UART/Parameter FSM 상태, 30 ms 피드백, coupled shoulder 안전 조건을 원자적으로
검증할 수 없습니다. T228의 ACK는 실제 FAULT_HOLD 성공을 보장하지 않습니다.
하드웨어 E-Stop 지원/배선은 미확인이며 GUI Stop과 독립적인 정지 수단이 필요합니다.

기존 명령 분석과 향후 설계는 [STOP_DESIGN.md](STOP_DESIGN.md)를 참고하세요.
미구현 프로토콜 초안에는 새 T 번호를 배정하지 않았습니다. 모든 Servo 상태의 Stop 처리,
ID13 OFF/혼합 torque, Parameter BUSY, 새 목표 차단, 우선순위, 검증 window, 실패와
ERROR/FAULT_HOLD 정책, 별도 하드웨어 E-Stop 요구사항을 다룹니다. 자동 torque OFF를
기본 fallback으로 제안하지 않습니다.

### 변경 파일 / 검증

추가: `app/fault_monitor.py`, `app/widgets/fault_panel.py`, `app/widgets/safety_panel.py`,
`STOP_DESIGN.md`, `tests/test_fault_monitor.py`, `tests/safety_fault_smoke.py`.
수정: `app/main_window.py`, `app/diagnostics.py`, `app/widgets/manual_panel.py`,
`tests/test_diagnostics.py`, 이 README.

전체 단위/Mock/Worker **86개 통과**. Qt offscreen **8개 통과**: 기존 7개와
새 Safety/Fault FakeSerial 검사. 새 검사는 작업 없는 ERROR에서 경고/진단 수집,
FAULT_HOLD 지속 감시, 이전 정상 상태/사건 보존, idle 조회 복귀, STOP/T228 비활성
및 무전송, T215 별도 경로, HOMING+ID13 ON에서도 T228 차단, UART timeout/연결 해제 후
정지 미검증 표시를 확인했습니다. 기존 완료 단일 확정·작업 폴링 종료·수동 제어·Pose·
HOME/PARK Snapshot/FSM 회귀도 통과했습니다.

```bash
cd gui
.venv/bin/python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/safety_fault_smoke.py
```

실제 ESP32/모터, 물리 Stop/Hold Abort, E-Stop 배선/정지 성능은 **미검증**입니다.
실기에서는 idle/ERROR/FAULT_HOLD 조회 주기와 freshness, 오류 시각/이력/진단 내용,
실제 화면 크기의 스크롤 사용성, 기존 수동 동작 회귀를 확인해야 합니다.
펌웨어는 분석만 수행했으며 수정·commit/push하지 않았습니다.

## Position Tracking — T232 상세 / 장기 기록, 그래프, CSV

[펌웨어 기록 구조와 프로토콜](../docs/POSITION_TRACKING_DIAGNOSTICS.md)을 기준으로 동작합니다.
현재 자세/모터 정지 확인용이 아닌 **저장된 과거 진단 기록**입니다. `last_tx_goal`은 성공한
UART 송신값이고 서보 레지스터를 읽은 값이 아닙니다. `servo_goal_readback`은 항상 null입니다.

### 조회 방법

1. UART 연결 후 Position Tracking 탭에서 **최신 T232**를 누릅니다. 연결 시 자동 조회/제어는 없습니다.
2. Detailed(20 ms), Long-term(3 s + 이벤트), Merged(두 기록)를 선택합니다.
3. Run ID 0은 최신 실행입니다. 요약의 `previous_run`을 입력하면 다른 뱅크의 보존 기록을 조회합니다.
4. HOME/PARK 종료 후 **완료 / Fault 기록 받기**를 누릅니다. COMPLETED 또는 FAILED/frozen 기록을
   순차 다운로드합니다. 실행 중에는 전체 다운로드가 대기하고, Live latest만 낮은 우선순위로 허용합니다.
5. Merged 다운로드는 상세 기록 후 같은 run의 장기 기록을 받습니다. 선택을 바꾸면 받은 기록만 필터링합니다.
6. **CSV 저장**은 현재 및 이전에 받은 run/session의 부분 기록까지 포함합니다. 파일 쓰기는 별도 QThread에서 합니다.

Run Summary에는 HOME/PARK, run/status, 시작/종료 ESP timestamp, 두 기록의 로컬 샘플 수,
수신 범위(초), 장치 seq 범위, frozen/truncated/overwritten/dropped, 이전/퇴거 run이 표시됩니다.
완료 정보는 물리적 Torque OFF 확인과 다릅니다. 정상 PARK의 firmware COMPLETED는 기존 DISARMED
및 torque-off 검증 이후에만 기록됩니다. HOME 정상 완료는 ARMED이며 torque OFF가 아닙니다.

### 기록 범위와 누락

- 상세 128개는 최근 약 2.56초, 장기 256개는 3초 주기와 phase/stage, 목표 도달, 종료 이벤트입니다.
  480초 HOME 흐름을 장기 기록으로 추적하지만 전체 구간의 고주파 진동을 복원할 수는 없습니다.
- 장기 버퍼 포화 시 최초 구간과 종료 샘플을 보존하고 `truncated/dropped`로 알립니다.
  상세의 `overwritten`은 최근 구간 이전의 기록 손실을 나타냅니다.
- 두 뱅크 중 Fault 뱅크는 다음 정상 실행 동안 보존됩니다. 두 뱅크 모두 Fault인 경우
  다음 실행은 더 오래된 Fault를 대체하며 `evicted_run`에 표시합니다. 메모리는 재부팅 시 사라집니다.
- GUI는 같은 session/run/type/seq의 중복을 제거하며 run/type/범위 변경, 누락, 응답 불일치를
  INCOMPLETE로 표시합니다. 이미 받은 부분 기록은 disconnect나 새 run 조회로 삭제하지 않습니다.
  이전 기록은 CSV에 포함되며 그래프는 현재 선택 run만 그립니다. 로컬 기록 삭제/앱 종료 전 CSV로 보관하세요.
  현재 run은 최대 2048개이며 이전 run은 로컬 삭제까지 메모리에 남습니다.
- `COMPLETE`는 요청한 보존 범위를 다운로드했다는 뜻입니다. `truncated/overwritten`이 있으면
  전체 실행의 모든 상세 샘플을 받았다는 뜻이 아닙니다. uint32 seq wrap 다운로드는 지원하지 않습니다.

### 그래프 / CSV

Position: Final Goal, Commanded Goal, Last TX Goal, Actual Position.
Error: signed target/tracking error. Velocity와 Current는 별도 그래프(raw 단위, A/mA 아님).
시간축은 ESP 기록 timestamp로 정렬합니다. Merged에서도 서로 다른 스트림을 이어 붙이지 않습니다.
같은 스트림의 연속 seq이고 시간 간격이 표준 주기의 1.5배 이내인 경우만 선으로 잇습니다.
invalid 또는 기록 당시 feedback age >30 ms인 값은 그래프에서 제외하고 CSV에는 보존합니다.
이벤트가 있는 장기 기록의 간격은 균일하지 않습니다. 휠로 확대, 드래그로 이동, 시점 복귀 버튼으로 초기화합니다.

CSV는 UTF-8 BOM이며 session, run, record_type, seq, timestamp_us, 모든 목표/피드백/오차,
velocity/current, phase/stage, TX 상태/시각, 원본 feedback timestamp/age, stable_count,
comm_state, terminal/reason/event_flags, capture_status, frozen, start/end, sample_interval_us,
truncated/overwritten/dropped/missing_before와 다운로드 상태를 저장합니다.
`servo_goal_readback`은 문자열 `null`로 미측정임을 명시합니다. 이전 run과 새 run을 구분해 분석하세요.

### 스케줄링과 안전

제어 사전검사/승인/재검증/ACK > T211/T229 작업 상태 > 일반 T211/T221 > T232 순서입니다.
단일 SerialWorker/outstanding 요청을 유지하며 T232는 최대 2 Hz, 재전송/추가 UART 없음.
한 뱅크 최대 384개는 최소 약 192초가 필요합니다. 제어/상태 조회가 있으면 더 느려집니다.
이미 송신한 응답은 버리지 않고, 수동 작업 중 새 bulk 조회를 보류합니다.
Timeout은 기존 정책대로 연결을 종료하고 부분 기록을 남깁니다. 자동 Servo OFF/Recovery는 없습니다.
읽기 전용 JSON 창에서도 T232의 seq/run/record_type만 허용하며 제어 명령은 허용하지 않습니다.

### 검증

```bash
.venv/bin/python -m unittest discover -s tests -q
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/tracking_gui_smoke.py
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/tracking_runs_gui_smoke.py
```

실제 C++ recorder/formatter의 HOME/PARK/Fault/포화 기록을 Python 파서에 전달하고,
Fake Serial → SerialWorker → Qt 그래프 픽셀 및 CSV까지 검증합니다. 기존 Manual Control/Pose
회귀 테스트도 함께 실행합니다. 실기 UART/모터 동작, 실제 ID14 진동 원인 및 보드에서의
주기 실행 시간/stack high-water는 별도 검증 대상이며 자동 테스트 PASS로 주장하지 않습니다.

이번 통합 검증: GUI 단위/Mock/Worker/C++ 연동 **116개 통과**, Qt offscreen **10개 smoke suite 통과**.
ESP-IDF 6.1 새 빌드 디렉터리 전체 빌드 및 기존 HOME/PARK 회귀 검사를 통과했습니다. 실물 검증은 미실시입니다.

## T233 ST3215 Register Diagnostics

Servo Feedback 영역 하단에 읽기 전용 Register Diagnostics를 제공합니다.
PARK 완료 후 **Servo ID 11~17 선택(기본 ID14) → Register Read**로 사용합니다.
연결된 최신 T211이 DISARMED / ARMED / ERROR 중 하나를 확인해야 버튼이
활성화됩니다. DISARMED에서만 `torque_off_verified=true`가 추가로 필요합니다.
ARMED/ERROR에서는 Torque OFF, feedback_valid, initialization_complete, move_allowed를
READ 허용 조건으로 요구하지 않습니다. 이는 제어 명령 허용이나 ERROR 해제가 아닙니다. T211이 STALE이면 상단 T211 또는 `상태 갱신 (T211)`을 사용하세요.
Register Read는 기존 캐시에 더해 새 T211 사전검사를 수행하며, 펌웨어가 최종
UART/Parameter FSM 안전 조건을 검사합니다. HOMING/PARKING/FAULT_HOLD 및 그 외 상태에서는 보내지 않습니다.
연결 불명확, T211 실패/STALE, 제어 작업 또는 상태 동기화 대기 중에도 비활성화합니다.

요청은 `{"T":233,"id":14}`, 결과 조회는 `{"T":233}`입니다. 일반 JSON 입력으로는
T233을 보낼 수 없습니다. 접수 ACCEPTED는 완료가 아니며, 같은 Servo ID/request_seq와
펌웨어 시각을 확인해 결과를 추적합니다. 결과 조회 간격은 최소 500ms, 전체 대기는
10초입니다. 자동 재접수/재시도는 없습니다. 실패 후 사용자가 Register Read를 다시
선택해야 합니다. BUSY/active=true는 조회 진행 중, BUSY/active=false와
UART_OR_CONTROL_BUSY는 UART/제어 작업으로 인한 접수 거절이며 서보 READ 실패가 아닙니다.

단일 SerialWorker 및 단일 outstanding 요청을 유지합니다. 우선순위는
Manual Control/안전 → FSM 및 일반 상태 조회 → T233 요청/결과 조회 → T232 다운로드입니다.
이미 전송된 요청은 완료를 기다립니다. 새 제어 요청은 T233 추적을 중단하고 기존
제어 사전검사를 진행합니다. 펌웨어에서 이미 접수한 진단을 취소하거나 재전송하지 않습니다.
T232 부분 기록은 보존되며 진단 종료 후 스케줄링을 재개합니다.

표는 실제 unsigned raw 값, 항목별 ESP 측정 시각(µs), 미측정 N/A/NOT_READ 및 실패 코드를
표시합니다. `velocity_limit: UNSUPPORTED`는 정상적인 미지원 항목입니다.
Goal Position은 **조회 시점의 레지스터값**이며 HOME/PARK 도중 또는 T232 당시 값이 아닙니다.
COMPLETE는 지원 레지스터 전체 조회 성공, FAILED는 일부 값을 얻었어도 전체 실패입니다.
연결 해제·통신 오류·부팅 로그·seq/ID/시각 불일치·전체 Timeout은 UNKNOWN으로 중단하고
이전 결과를 현재 결과와 구분해 보존합니다. 부팅 로그가 없고 seq/시각까지 우연히 일치하는
재부팅은 프로토콜에 boot/session ID가 없으므로 완전히 식별할 수 없습니다.

자동 검증 (하드웨어 미사용):

```bash
QT_QPA_PLATFORM=offscreen .venv/bin/python -m unittest discover -s tests -q
QT_QPA_PLATFORM=offscreen .venv/bin/python tests/register_gui_smoke.py
```

신규 단위 검사는 인코딩/입력 우회, ACCEPTED/COMPLETE/FAILED, 두 종류 BUSY,
NOT_ALLOWED, seq 불일치, Timeout/연결 해제 보존, 중복 클릭, 상태/토크 제한을 다룹니다.
Offscreen 검사는 실제 QThread + Fake Serial로 T211/T221 우선순위, 단일 T233 접수,
결과 표 렌더링, T232 재개, Manual Control 우선 처리와 연결 해제를 검증합니다.
실제 ESP32 레지스터값, 물리 동작, USB 재부팅/실제 통신 지연은 **NOT TESTED**입니다.

이번 변경 검증 결과: GUI 단위/Worker/기존 C++ 연동 테스트 **129개 PASS**,
Qt Offscreen 시나리오 **11개 PASS**(기존 10개 + T233 1개).
펌웨어/T233 프로토콜 변경, 업로드, 실제 모터 구동, commit/push는 수행하지 않았습니다.


### T233 ARMED/ERROR GUI 접근성 갱신

ID12/ID13을 선택하고 Register Read를 누르면 새 T211 사전검사 후 해당 ID를 조회합니다.
결과의 ID와 request_seq를 함께 확인하므로 다른 서보 응답을 현재 결과로 표시하지 않습니다.
기존 500ms 결과 polling, 10초 전체 Timeout, 중복 접수 차단, 이전 결과 보존은 유지합니다.
일반 JSON 입력의 T233 차단, T232/Manual Control의 권한과 우선순위는 변경하지 않았습니다.
T233 WRITE, 자동 Servo OFF/Recovery는 추가하지 않았습니다.

기존 표에 `present_position`, `present_current`, `present_load`, `present_voltage`,
`servo_status`와 각 항목의 측정 시각/오류를 추가합니다. 값은 unsigned raw이며
`servo_status`는 bitmask입니다. 부하 값은 힘 측정값으로 해석하지 않습니다.
구형 firmware에서 추가 필드가 없으면 N/A(NOT_READ)로 표시합니다.
필드를 제공한 경우 raw 값/측정 시각/실패 코드를 검증하며 잘못된 응답을 정상값으로 표시하지 않습니다.

검증: 전체 단위/Worker/기존 C++ 연동 133개 PASS. T233 Offscreen/Fake Serial은
DISARMED/ARMED/ERROR, ID12/13 전송 및 표시, ERROR 상세 조회 우선순위,
HOME/PARK/T211 실패 차단, T232 재개와 기존 제어 우선순위를 검증합니다.
실제 ESP32 통신/모터 동작은 NOT TESTED입니다.


### General POSITION MOVE 탭 (T102 / T240 / T241)

같은 POSITION MOVE Worktree의 `Position Move` 탭에서 사용합니다. 기존
Manual Control / HOME / PARK / Servo OFF와 분리된 승인 경로이며 SerialWorker는
하나만 사용합니다. 실제 펌웨어의 MOVE/STOP 출력 게이트는 OFF이므로 실행 버튼이
차단되는 것이 정상입니다. initialization/calibration 또는 출력 게이트를 GUI에서
변경하거나 우회하지 않습니다.

1. 연결 후 **Refresh Speed / Reconcile**로 T211 → T240 → T241을 조회합니다.
   연결 직후 자동 명령은 없습니다. 속도 표시에는 실제 T240 응답만 사용합니다.
2. Base / Shoulder / Elbow / Wrist / Roll / Hand 목표를 **degree**로 입력합니다.
   승인된 T102만 radian으로 변환해 전송합니다. 일반 범위는 Base/Roll ±180°,
   Shoulder/Wrist ±90°, Elbow 0..180°, Hand 61.5234375..298.4765625°입니다.
   C++ float32 경계와 raw 표현 가능 범위도 검사하므로 일부 정확한 끝점은 거부될 수
   있습니다. MOVE raw 범위는 ID11/16 0..4095, ID12/13/15 1023..3071,
   ID14 1024..3071, ID17 700..3396입니다. 자동 클리핑/보정하지 않습니다.
3. 현재값 불러오기는 정상 T221 및 엄격한 JointMapper를 사용합니다. 수신 경과와
   oldest_age_us를 합한 age가 500ms를 넘으면 거부합니다. 진단용 범위 경고 자세는
   MOVE 목표로 자동 승인되지 않습니다. 목표 입력과 현재 피드백 표시는 별개입니다.
4. Set Speed는 DISARMED + fresh T211에서만 허용합니다. 10..300 정수 counts/s,
   RAM 전용이며 재부팅하면 펌웨어 기본값으로 돌아갑니다. ARMED에서는 조회만 가능합니다.
5. MOVE/Retarget은 ARMED, POSITION, move_allowed, initialization_complete,
   calibration_valid, 실제 T240 출력 게이트를 확인합니다. STOP은 RUNNING과
   T240/T241 두 출력 게이트를 요구합니다. 모든 전용 쓰기는 승인 전후 새
   T211/T240/T241 조회, 기본 No 승인, 송신 직전 1초 유효기간 검사를 거칩니다.
   표시/버튼 캐시의 2초 freshness와 송신 승인 유효기간은 다릅니다.

실제 JSON:
```
{"T":102,"base":0.0,"shoulder":0.0,"elbow":1.5707963267948966,"wrist":0.0,"roll":0.0,"hand":1.5707963267948966}
{"T":240}
{"T":240,"max_speed":100}
{"T":241}
{"T":241,"cmd":1}
```

일반 JSON 입력창은 승인된 RAW 쓰기도 지원합니다. 전용 패널은 별도의
typed authorization과 승인 전후 상태 조회를 유지합니다. 전용 T102는
T 없는 정확한 ACK, T240/T241은 T 및 QUERY/CONFIGURED/ACCEPTED 상태를 검증합니다.
잘못된/지연 ACK, Timeout, 연결 해제에서 재전송하지 않습니다. STOP도 진행 중인
UART 요청 응답을 기다리며 중간 취소나 두 번째 포트로 우회하지 않습니다.

전용 사전검사/승인/ACK가 자동 조회·T233/T232보다 우선합니다. 실행 중에는
T211/T240/T241/T221을 하나씩 약 300ms 최소 간격으로 순환 조회합니다. 신규 자동
조회는 쌓지 않습니다. 기존 Manual Control 작업과 상호 배제하고, MOVE 송신 시
이전 Parking 확인 이력을 소비합니다. 일반 제어 탭은 MOVE 종료 및 상태 확인 후
다시 사용할 수 있습니다. 실행 중 STOP은 Position Move 탭의 별도 버튼입니다.

ACK는 완료가 아닙니다. RUNNING → STOP_REQUESTED → STOPPING → SETTLING →
STOPPED_HOLD를 표시하며 정상 MOVE 완료는 SETTLED입니다. **STOPPED_HOLD는
Torque OFF가 아니고 소프트웨어 STOP은 하드웨어 E-Stop이 아닙니다.** 자동 T0,
Servo OFF, PARK, Recovery를 호출하지 않습니다. T102는 일회성이며 주기 재송신하지
않습니다. 진행 중 Retarget은 이전 ACK 확인과 새로운 승인/재조회 후 한 번 전송합니다.

UNKNOWN은 재연결만으로 지우지 않습니다. 별도의 Refresh/Reconcile로 실제 펌웨어를
조회해야 하며 firmware UNKNOWN은 계속 잠급니다. 통신이 끊겨도 이전 목표가
실행 중일 수 있습니다. 부팅 로그를 받으면 캐시를 폐기하고 재동기화를 요구합니다.
펌웨어에 request/session ID가 없으므로 완전한 명령 상관관계 보장은 불가능합니다.
ACK 뒤 진행 증거 없이 곧바로 과거 SETTLED가 보이면 UNKNOWN으로 처리합니다.
동일 목표 재요청 및 빠른 완료에서는 이 보수적 정책으로 UNKNOWN이 될 수 있습니다.

검증은 실제 포트 없이 단위 테스트와 QThread/Fake Serial 및 Qt Offscreen으로 수행합니다:
```bash
QT_QPA_PLATFORM=offscreen python -m unittest discover -s tests -v
QT_QPA_PLATFORM=offscreen python tests/position_move_gui_smoke.py
```
실제 ESP32/USB UART, KCF 연동, 모터 이동·감속·토크 안전성: **NOT TESTED**.
기존 미커밋 감속 STOP 펌웨어 수정은 보존하며 이번 GUI 작업에서 변경하지 않습니다.


## Initialization / Calibration / Application READY

T211의 `application_ready=true`가 최신 응답에서 확인되어야 Position Move를
허용합니다. 초기화, Calibration, 현재 Servo ON 세션의 FULL HOME, 정상 피드백이
모두 필요합니다. 기존 출력 게이트/승인 전후 재검사도 그대로 적용합니다.
READY는 HOME 위치에 계속 있어야 한다는 뜻이 아니며 MOVE/STOPPED_HOLD에서는
유지할 수 있습니다. BASE_ONLY는 READY를 부여하지 않습니다.

Status와 Position Move는 READY/NOT_READY 원인을 표시합니다. Manual Control의
Servo ON/PARK/HOME/OFF 조건과는 별개입니다. T219로 INIT 완료를, T220으로 저장
기록 존재·구조 검증·기계적 검증·유효성을 각각 확인합니다. NVS 기록 존재만으로
보정 완료가 아닙니다. 조회 전/연결 해제 후에는 UNKNOWN입니다.

Calibration 등록은 비활성이고 GUI에 등록/READY 설정 기능은 없습니다. 실제
기계적 확인과 등록 절차는 미구현입니다. 이전 펌웨어가 READY 필드를 보내지
않으면 MOVE는 차단됩니다. 상세 저장 형식과 정책은
[Application Readiness](../docs/APPLICATION_READINESS.md)를 참조하세요.
실제 플래시 저장·모터 구동 시험은 수행하지 않았습니다.


## Development Calibration Bypass

`main/application_readiness.h`의 `MOTOR_CALIBRATION_TEST_BYPASS` 기본값은 **0**입니다.
개발 빌드에서 1로 설정하면 READY의 Calibration 허가 조건과 검증된 FULL HOME
성공 이력 저장 조건에서만 Calibration 유효성을 대체합니다. 제조사 고정
JointMapper 좌표계를 사용하며 영점·범위·목표·NVS 데이터는 변경하지 않습니다.
`calibration_valid`는 실제 검증 결과 그대로이며, T211/T219의 별도 boolean
`calibration_bypass_active`가 컴파일 플래그 활성 여부를 표시합니다(이미 정식
Calibration이 유효한 경우에도 플래그가 켜져 있으면 true).

INIT, 현재 세션 FULL HOME, ARMED, 피드백 최신성·관절 범위·Shoulder 커플링,
UNKNOWN/통신 오류/수동 명령 대기 차단은 유지합니다. Servo OFF/PARK/오류 등은
기존대로 READY를 해제합니다. GUI는 최신 T211의 READY와 기존 조건을 확인한
뒤 실제 Calibration 또는 명시적인 bypass=true 중 하나를 요구합니다.
GUI에는 bypass를 켜는 제어 기능이 없으며, 개발용 우회를 정식 보정과 구분해
표시합니다. 신규 필드가 없으면 우회는 허용하지 않습니다.

Bypass는 물리적으로 보정된 기구임을 보증하지 않습니다. 이번 변경에서는
`MOTOR_POSITION_MOVE_OUTPUT_ENABLE=0`, `MOTOR_POSITION_STOP_OUTPUT_ENABLE=0`을
유지합니다. 실제 NVS 기록·펌웨어 업로드·모터 구동 시험은 수행하지 않았습니다.


## 2026-12-07 GUI 통합 — RAW / POSITION / 단일 관절

기준: GitHub main `264fb7e`. 이번 변경은 gui/에만 적용하며 펌웨어는 수정하지 않습니다.

### RAW 입력

정수 T를 포함한 단일 JSON object(512 bytes 이하)를 허용합니다. 중복 키,
비유한 숫자, 여러 줄 명령은 거부합니다. 기존 읽기 조회는 즉시 전송하며,
나머지 RAW 명령은 기본 No인 확인창을 거칩니다. GUI가 명령 번호/목표/토크를
허가하는 것은 아니며 펌웨어가 최종 판단합니다. RAW 확인 중에는 새 자동 조회와
Manual/POSITION/Register 작업 시작을 막고 승인 직전에도 점유 상태를 재검사합니다.
진행 중인 Manual/POSITION 작업과 RAW 쓰기를 섞지 않습니다. RAW ACK 이후의
POSITION UNKNOWN은 다음 RAW 요청을 막지 않지만, 전용 제어에는 별도 Refresh가
필요합니다. RAW 쓰기는 PARK 성공 이력과 T211/POSITION 캐시를 무효화합니다.
확인창은 연결 해제 시 취소합니다. RAW 응답은 콘솔 결과/로그에 표시하며 실제
동작 완료로 해석하지 않습니다.

Worker는 읽기, 승인된 Manual/POSITION, 명시적 RawRequest를 구분합니다.
T233 Register Read는 기존 진단 응답 경로를 사용합니다. 한 UART 요청만 처리하고
Timeout/손상된 ACK에서는 세션을 종료하며 자동 재전송하지 않습니다. 미리 수신된
데이터를 먼저 처리하며 다른 T 응답은 RAW ACK로 사용하지 않습니다. 일반 T 없는
ACK는 정확한 ok/status 형식만 허용합니다. T240/T241은 QUERY와 설정/STOP ACK를
구분합니다. request_id가 없는 프로토콜에서는 **새 요청 이후 도착한 동일 형식의
과거 ACK를 완전히 구별할 수 없습니다**. 감지 가능한 중복/지연 ACK는 연결을
종료하고, ACK만으로 완료를 판정하지 않습니다. 알려지지 않은 RAW 명령이 다른
응답 형식을 사용하거나 응답하지 않으면 상관관계 불명/Timeout으로 종료될 수 있습니다.

### 속도 / MOVE / STOP / Resume

1. Refresh로 T211/T240/T241 상태를 확인합니다.
2. 속도는 DISARMED에서 10~300 counts/s 범위로 설정합니다. 표시값은 응답 기준입니다.
3. MOVE는 관절 degree 입력 후 승인 전후 재조회를 거쳐 T102를 한 번 전송합니다.
4. RUNNING에서 T241 감속 STOP을 요청하면 STOP_REQUESTED/STOPPING/SETTLING을
   관찰하고 STOPPED_HOLD를 확인합니다. Torque OFF나 E-Stop 완료가 아닙니다.
5. **다른 목표**를 입력하고 Resume을 누릅니다. 이전 목표를 자동 재전송하지 않고
   새 T102의 사전검사/승인/재검사 경로를 사용합니다. GUI가 알고 있는 중단 목표와
   같은 raw 목표는 차단합니다. GUI가 이전 목표를 모르면 펌웨어 검사가 최종 판단합니다.
   새 RUNNING 관측 없이 즉시 완료 응답만 오면 UNKNOWN 정책을 유지합니다.

### T221 기준 단일 관절 변경

Position Move에서 `base만 변경` 등 선택 모드를 고르면 선택 관절 입력만 목표로
사용하고 나머지 관절은 최신 T221로 구성합니다. 구성된 전체 입력을 승인 전에
표시합니다. T221 수신 경과 + oldest_age는 500ms 이내여야 하며 raw 속도는
각각 ±50 이내여야 합니다. 승인 전후 T221을 추가 조회하고 송신 직전에도 검사합니다.
유지할 관절의 목표가 최신 실측에서 2 counts 넘게 벗어나면 자동 보정 없이 취소합니다.
Shoulder는 ID12 기준의 한 관절로 변환되며 목표 ID12+ID13은 4094입니다.
예: 1695/2397에서 Base만 변경하면 Shoulder 목표는 1695/2399이며, 이 2-count
차이를 명시적으로 제한합니다. 시작 결합 오차 10 counts 초과도 거부합니다.
Shoulder 자체를 변경할 때의 경로·방향·최소 이동량 판정은 펌웨어에 맡기며,
GUI가 목표를 변경하여 검사를 우회하지 않습니다. 이 기능은 실측 그대로의
7개 독립 raw HOLD가 아니며 실제 움직임/기구 안전을 보증하지 않습니다.

검증: `QT_QPA_PLATFORM=offscreen .venv/bin/python -m unittest discover -s tests`,
`tests/position_move_gui_smoke.py`, `tests/raw_gui_smoke.py` 및 기존 offscreen
smoke를 실행합니다. 실제 UART/모터 시험은 수행하지 않았습니다.


### T233 전체 서보 조회 및 저장

Register Diagnostics에서 최신 T211 상태를 확인한 뒤 **Read All (ID11–17)**을 누릅니다.
개별 Register Read도 그대로 사용할 수 있습니다. DISARMED(토크 OFF 검증), ARMED,
ERROR에서만 시작하며 각 ID마다 새 T211을 확인합니다. 단일 Worker에서 상태/제어 요청을
우선하고 T233은 T232 다운로드보다 먼저 처리합니다.

ID/request_seq/측정 시각이 일치하는 inactive 종료 응답 이후 다음 ID로 진행합니다.
active BUSY는 진행 상태입니다. 종료 BUSY 또는 접수 BUSY는 1초 대기 후 최대 2회
재시도하고 모든 시도 원본을 보존합니다. FAILED 등 확정 실패는 다음 ID로 진행합니다.
10초 조회 Timeout, 응답 불일치, 연결 해제는 완료 여부가 불확실하므로 전체 조회를
중단합니다. Cancel은 추가 요청만 중단하며 이미 펌웨어에 전달된 READ를 취소하지 않습니다.

표에는 ID별 결과와 Offset raw/부호 해석값, EEPROM Lock, Present/Goal/Torque가 표시됩니다.
Encoding은 개별 결과 설명에 표시되며 미지원 이전 펌웨어 필드는 NOT_READ/N/A입니다.
Save JSON은 `t233_YYYYMMDD_HHMMSS.json`을 제안하고 Copy All은 동일 JSON을 복사합니다.
`results`는 ID별 마지막 결과, `attempts`는 실패/재시도를 포함한 모든 응답 원본과
수신 시각, `unqueried_ids`는 미조회 ID입니다. Timeout/취소처럼 응답이 없으면
`response: null`로 기록하며 펌웨어 응답을 만들어내지 않습니다. 새 Read All은 새 수집을
시작하므로 이전 수집은 먼저 저장하세요. 진단 결과는 조회 당시 값이며 현재 상태를 보장하지 않습니다.
