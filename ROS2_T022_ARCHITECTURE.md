# ROS 2 / Raspberry Pi 5 / WSL Gazebo / Windows QGC 구성

2026-12-04 사용자가 지정한 목표 환경이다. C++ 제어기의 Simulink 대응 모델에 이어 `ros2/velocity_offboard`에 SITL용 ROS 2 송신·감독 노드를 추가했다. 재부팅 실행 순서는 `SITL_재부팅_실행안내.md`를 따른다. 실제 T022/PX4 폐루프 비행과 Raspberry Pi 배포를 완료했다는 보고서는 아니다.

## 역할 배치

```text
실기:
Raspberry Pi 5
  - ROS 2 C++ 제어 노드: 고도/수직속도, q_d, thrust_body
  - Hailo 추론 노드: 영상/인식이 필요한 경우 별도 실행
       │ PX4와 맞는 ROS 2 메시지 / DDS 연결
       ▼
PX4 FC: 자세·각속도 제어 + 모터 할당

시뮬레이션:
Windows VS Code ─ WSL Remote ─ ROS 2 C++ 제어 노드
                                │ DDS
                                ▼
                            PX4 SITL ⇄ Gazebo T022
                                │ MAVLink
                                ▼
                         Windows QGroundControl

Windows MATLAB/Simulink:
  C++ 알고리즘의 블록 표현과 동일 입력 재생 검증
```

Hailo 추론 완료를 기다리느라 고도 제어 주기가 지연되지 않도록 추론과 제어 주기를 분리한다. 현재 추력/고도 제어기는 영상 입력이나 Hailo를 요구하지 않는다. 영상 제어를 추가할 때는 결과의 timestamp·age·timeout을 별도로 처리한다.

WSL과 Raspberry Pi에서 같은 순수 C++ 제어기 코어를 사용하고, ROS 2 노드가 상태 조립·시간 정렬·설정·출력 유효성·모드 감독·발행을 담당하도록 분리하는 구성이 적합하다. Pi의 실제 OS/ROS 2/Hailo 버전과 DDS 연결 방식은 아직 지정/확인되지 않았다.

## 현재 로컬 확인 결과

| 항목 | 확인 |
|---|---|
| WSL 배포판 | Ubuntu-22.04 |
| ROS 2 설치 경로 | `/opt/ros/humble` |
| Gazebo | `gz sim --versions`: 8.14.0 |
| VS Code | WSL의 VS Code 서버 실행 중. 기존 편집 세션은 변경하지 않음 |
| PX4 소스 | `/home/ghm8260/PX4-Autopilot`, `f051a9d4e7` |
| MATLAB/Simulink | R2024a Update 8, Simulink 라이선스 사용 가능 |
| XRCE agent 실행 파일 | `/home/ghm8260/tracking_rate/dependencies/build-agent/MicroXRCEAgent` 발견. 기본 PATH에는 없음 |
| 기존 ROS 2 workspace | tracking의 `ros2_ws`, tracking_rate의 `ekf_ws`, `offboard_ws` 발견 |
| 실행 중 PX4/Gazebo/agent | 확인 시점 프로세스 이름 목록에서 발견되지 않음 |

기존 `tracking_rate/offboard_ws/src/px4_msgs`는 일부 메시지만 가진 구성으로, 확인한 목록에는 `VehicleAttitudeSetpoint.msg`가 없었다. 이 workspace를 그대로 자세 Offboard 노드에 사용할 수 있다고 가정하면 안 된다. 로컬 PX4의 `msg/versioned/VehicleAttitudeSetpoint.msg`는 `MESSAGE_VERSION = 1`이며 `q_d`, `thrust_body`, `yaw_sp_move_rate`, `timestamp`를 정의한다. 실제 ROS 2 토픽 이름·버전·메시지는 선택한 펌웨어 빌드와 맞춰 확인해야 한다.

QGC는 Windows의 관제·미션·모드·로그 확인 경로이며, 커스텀 제어 루프의 실시간 계산에 포함하지 않는다. WSL ↔ Windows MAVLink와 DDS transport endpoint/clock 설정은 앞으로 연결 시 확인할 항목이다.

## T022 두 사본의 차이

사용자가 tracking의 모터 추력 계수를 채택했다. 새 SITL은 tracking 사본 전체를 시험 폴더로 복사해 `0.00001781`을 검사하며, 해당 추력 변환과 공력 계수도 일관되게 유지한다. 두 원본과 기존 프로젝트 설정은 수정하지 않는다. 두 파일 모두 `T022`라는 이름을 쓰지만 같은 동역학으로 취급할 수 없다.

| 항목 | PX4 폴더 사본 | tracking 프로젝트 사본 |
|---|---|---|
| SDF | `/home/ghm8260/PX4-Autopilot/Tools/simulation/gz/models/T022/model.sdf` | `/home/ghm8260/tracking/project/simulation/t022/model.sdf` |
| 총 링크 질량 | 5 kg | 5 kg |
| 최대 모터 회전속도 설정 | 1915.85 rad/s | 1915.85 rad/s |
| 모터 추력 계수 | 0.00001246 | 0.00001781 |
| 수평 CdA x/y | 0.23 / 0.23 | 0.19 / 0.19 |
| 수직 CdA z | 0.113 | 0.0215 |
| 모터 플러그인 | `gz-sim-multicopter-motor-model-system` | `libT022MulticopterMotorModel.so` |
| 전진비에 따른 추력 감소 설정 | SDF에 해당 활성화/테이블 선언 없음 | `enable_advance_ratio_correction=true`, CT(J) 테이블 |
| 스케줄러 thrust_model_factor | 0.4 | 0.0 |
| 스케줄러 hover_thrust | 0.268 | 0.188 |
| 스케줄러 collective_headroom_ratio | 1.0 | 0.9 |
| 스케줄러 모터 회전속도 slew | 4000 | 8000 |
| 직접 기울기 feedforward_gain | 0.0 | 0.0 |

추력 계수만 비교하면 같은 회전수의 정적 `k*omega^2` 추력은 tracking 쪽이 약 42.9% 크다. 그러나 tracking 사본은 전진 유입에 따른 추력 감소도 적용하므로 **실제 고속 추력이 모든 조건에서 42.9% 크다는 뜻은 아니다**. 작은 항력 계수도 포함해 전체 모델로 비교해야 한다.

tracking SDF에는 로그 식별을 언급하는 주석이 있으나, 이번 작업에서 그 실측 자료와 기체를 대조하지 않았다. 해당 수치가 사용자의 330 km/h 실기와 맞는다는 검증으로 취급하지 않는다.

### 추력 스케줄러를 구분해서 다뤄야 하는 이유

두 SDF 모두 다음 입력 경로를 사용한다.

```text
PX4 motor_speed → ThrottleSchedulerPX4 → motor_speed_scheduled → motor model
```

tracking의 `ThrottleSchedulerPX4.cc`를 읽어 다음을 확인했다.

- 기울기 feedforward는 `mean*(1+(1/cos(tilt)-1)*feedforward_gain)` 형태다. 두 SDF의 값이 0이므로 이 직접 보상은 설정상 꺼져 있다.
- 출력/추력 곡선 변환, headroom, 회전속도 slew는 별도 기능이다.
- tracking 사본의 전진비 보정은 CT(J) 감소를 모터 회전속도에 공통 배율로 반영한다. 이 부분은 고속 추진 성능을 모델링하는 역할이다.

따라서 새 외부 제어기의 자세 기반 보상과 중복될까 봐 스케줄러를 통째로 제거하면, 공력/출력 변환까지 바뀔 수 있다. 외부 제어 로직과 물리 모델 보정을 분리해 적용 범위를 정해야 한다. 동일한 플러그인 파일명도 실행 환경의 plugin path에 따라 실제 로드 바이너리가 달라질 수 있으며, 이번에는 Gazebo를 실행해 로드 바이너리까지 검증하지 않았다.

새 `sitl/prepare.py`는 tracking의 `simulation/t022/model.sdf`, world, mesh, 별도 빌드한 tracking 플러그인을 시험별로 복사한다. `manifest.json`에 원본 경로·파일 해시·PX4 설정을 남긴다. 기존 tracking 추종 launcher는 사용하지 않는다.

## 새 ROS 2 연결부

현재 PX4 소스에서 필요한 `px4_msgs` 8종을 생성해 별도 workspace에서 빌드한다. 메시지의 `MESSAGE_VERSION`으로 토픽 접미사를 맞춘다. `VehicleAttitudeSetpoint`는 `_v1`, `VehicleLocalPosition`은 `_v1`, `VehicleStatus`는 `_v4`다. PX4 메시지가 바뀌면 재빌드해야 한다.

ROS domain 86, Gazebo partition `px4_velocity_t022`, Agent UDP 8888을 사용한다. 비활성 상태는 수신·진단만 한다. 사용자가 QGC에서 이륙하고 Hold에 둔 뒤 enable하면 2초간 heartbeat를 준비하고 Offboard를 요청한다. 상태에서 진입을 확인한 후 자세·추력 출력을 시작한다. 샘플 시간과 수신 watchdog, 유효성, EKF reset, 고도/수직속도 범위, 모드 이탈, 시험 시간 종료를 감독한다.

`initial_collective=0.188`은 시뮬레이터의 명목값이며 직전 PX4 출력 수신값이 아니다. 정밀한 출력 연속 인계와 고속 운용 감독은 추가 검증 대상이다. 설정과 절차의 상세 범위는 실행 안내를 참고한다.

원본 SDF의 경로·SHA-256·전체 플러그인 설정은 `verification/t022_model_comparison.json`에 기록했다. Simulink 모델은 두 T022 중 하나를 임의로 탑재하지 않으며, 제어 알고리즘만 표현한다.

## 실제 DDS 연결 수정

사용자가 실행한 SITL에서 기본 participant는 Agent 연결과 시간 동기화가 되었지만 ROS 2 쪽 PX4 발행자가 발견되지 않았다. Fast DDS XML에 px4_participant를 추가하고 PX4 UXRCE_DDS_PTCFG=2를 적용한 뒤 실제 상태 수신과 feedback=1을 확인했다. 해당 프로필은 ROS 2와 동일한 loopback UDP 및 1,200바이트 메시지 크기 설정을 사용한다.

ROS CLI 데몬을 사용하는 조회도 대기 상태에 머물렀으므로, status 실행은 --no-daemon으로 직접 구독한다. sitl/reconnect_dds.py는 비행 모드를 변경하지 않고 DDS만 재연결하며, 현재 실행의 설정 변경을 별도 로그로 남긴다. verification/dds_live_verification.json은 실제 수신 검사 기록이다.


## 2026-12-04 공력/복귀 제어 개정
- 기존 수직 추력 투영식 코어와 SLX는 v1 참고 모델로 보존한다. 실행 노드는 AeroController를 사용한다.
- body-axis 항력을 NED로 회전하고, 전진비 CT(J), 로터 항력을 포함한 힘을 계산한다.
  고정 추력의 수직력 평형 자세를 탐색하고 실제 자세에서 필요한 추력을 별도로 역산한다.
- 모델은 네 모터 평균과 지정 wind_ned를 사용하며 모터별 차동·순간 회전 유동은 근사다.
  현재 기본 바람은 0이다. 실제 기체 모델로 식별·검증된 설정이 아니다.
- 감속 속도 기준을 2m/s²로 줄이고 속도 오차를 피드백한다. 자세 15°/s·추력 0.1/s 제한을 유지한다.
- 30초 정상 종료/사용자 false/조기 고도 경계는 stage=4 복귀, 인계 준비 후 stage=5 Hold 확인.
  feedback/EKF/hard envelope 오류와 hold_now는 즉시 중단 경로다.
- 실제 모델과 계수·CT 테이블 일치 여부를 준비 및 업데이트 실행 시 검사한다.
