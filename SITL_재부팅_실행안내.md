# 재부팅 후 T022 시험 — 1700m 감속 / 2000m 이내 정지·Hold

작업 위치: WSL Ubuntu-22.04의 /home/ghm8260/Px4_velocity.
개선 브랜치: feature/coordinated-transition-dob.
목표/상한 총추력85%, 공력25%, 원본 T022 SDF·CT(J)·모터·항력 계수 유지.
85%는 총추력 명령 상한이며 개별 모터 출력 상한이 아니다.
설정 원본은 config/controller.yaml. 시작 때 137개 값을 읽고 실행 중에는 바꾸지 않는다.
감속에는 동적 추력 하한·추력 도달 범위·감속 속도 예측·수직 외란 보상을 함께 사용한다.
실제 격리 PX4/Gazebo 검증 결과는 verification/aero_support25/braking_smooth/검증결과.txt.
기존 Simulink SLX는 최신 제어기와 동등하지 않다.

## 0. Windows 재부팅 후

Windows에서 QGC를 실행하고 PowerShell에서:
~~~powershell
wsl.exe -d Ubuntu-22.04
~~~
Ubuntu 셸에서:
~~~bash
cd ~/Px4_velocity
code .
~~~
VS Code 왼쪽 아래 WSL: Ubuntu-22.04 확인. 아래는 각각 별도 WSL bash 터미널이다.

## 1. 터미널 1 — 새 시험 준비

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
python3 sitl/controller_config.py
python3 sitl/prepare.py prepare
cat sitl/latest_run.txt
~~~

collective=0.85, cap=0.85, planned_brake=1700m, forward_limit=2000m 확인.
prepare는 새 실행 파일·설정·플러그인·DDS 구성의 스냅샷을 만든다.
기존 PX4/Gazebo가 실행 중이면 먼저 이전 시험을 종료한다.
이번 컴퓨터의 펌웨어/노드는 이미 빌드했다. 재부팅마다 재빌드할 필요는 없다.
다른 체크아웃에서 이번 소스를 복원하거나 DDS 발행이 누락됐다면, 지상/시뮬레이터 종료 상태에서 한 번:
~~~bash
bash verification/aero_support25/braking_authority/rebuild.sh
python3 sitl/prepare.py prepare
~~~
이 스크립트는 PX4에 각속도/모터출력/allocator 상태 발행을 추가하고 펌웨어·메시지·플러그인·노드를 빌드한다.

## 2. 터미널 2 — DDS Agent

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh agent
~~~

UDP8888, ROS_DOMAIN_ID=86. 다른 프로젝트의 Agent/노드를 함께 실행하지 않는다.

## 3. 터미널 1 — Gazebo

준비가 끝난 터미널1에서:
~~~bash
bash sitl/run.sh gazebo
~~~

T022_0와 시뮬레이션 시계가 움직이는지 확인한다.

## 4. 터미널 3 — PX4

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh px4
~~~

QGC 연결 확인. PX4 pxh>에서 필요한 확인:
~~~text
param show FD_FAIL_P
param show FD_FAIL_P_TTRI
~~~
각각80 /0.3. 기존 termination circuit breaker 설정은 유지했다.

## 5. 터미널 4 — 제어기

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh controller
~~~

output DISABLED, height_mode=capture_on_enable, u=0.850, forward_limit=2000.0m 확인.
제어기는 자동 arm/이륙하지 않는다.

## 6. 터미널 5 — 설정·피드백 확인

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
timeout 12s ros2 param get /velocity_offboard target_collective --no-daemon
timeout 12s ros2 param get /velocity_offboard planned_brake_distance_m --no-daemon
timeout 12s ros2 param get /velocity_offboard forward_distance_limit_m --no-daemon
timeout 12s ros2 param get /velocity_offboard braking_coordination_enabled --no-daemon
timeout 12s ros2 param get /velocity_offboard braking_thrust_coordination_enabled --no-daemon
bash sitl/run.sh status
timeout 12s ros2 topic echo /velocity_offboard/status --once
~~~

각각0.85 /1700 /2000 /true /true, feedback=1 확인.
모터출력·allocator·각속도까지 신선하고 유효해야 feedback=1이다.
응답이 없으면 터미널2~4와 ROS domain을 확인한다. 기다리기만 한 채 enable하지 않는다.
새 피드백 직접 확인:
~~~bash
timeout 12s ros2 topic echo /fmu/out/actuator_motors --once --qos-reliability best_effort
timeout 12s ros2 topic echo /fmu/out/control_allocator_status --once --qos-reliability best_effort
timeout 12s ros2 topic echo /fmu/out/vehicle_angular_velocity --once --qos-reliability best_effort
~~~

## 7. QGC에서 원하는 고도로 이륙한 뒤 Offboard 시작

QGC에서 직접 이륙하고 원하는 고도에서 안정 Hold를 만든다.
Armed/공중, nav=4, 수평·수직속도 각각0.5m/s 이하, 기울기10도 이하,
유효한 피드백 및 PX4 failsafe 없음이 필요하다. 20m로 맞출 필요는 없다.
터미널5:
~~~bash
ros2 service call /velocity_offboard/enable std_srvs/srv/SetBool '{data: true}'
~~~

Captured height reference와 h_ref 확인. enable 위치/기수 방향도 동시에 캡처한다.
60m에서 시작하면 고도 조기감속55/65m, 제어중단50/70m.
고도는 PX4 local -z이며 QGC 표시와 기준이 다를 수 있다.
2초 priming 중 기준에서0.5m 이상 움직이면 취소한다.
success=True는 요청 수락이며 실제 진입은 stage=3/nav=14로 확인한다.

## 8. 가속·감속·Hold 때 볼 상태

- 가속: u가0.85로 전환. 기본 전환5초/25deg/s/0.30/s이며 자세·고도 조건에 따라 더 걸린다.
- coordination_scale, transition_h_prediction, modeled_u: 가속 협조 상태/예측 고도/추력 모델값.
- vertical_disturbance: 추정 수직 가속도 외란(m/s²). 측정 바람이 아니며 모델 오차도 포함한다.
- forward_m 약1700에서 Controlled recovery: planned braking distance reached.
- remaining_m=2000-forward_m. 정지거리 예산 부족 시1700m 이전에도 보호 감속한다.
- stage4/phase5: 감속. u는85% 고정이 아니며 고도와 모터 제어 여유에 맞춰 내려간다.
- brake_floor: 동적 총추력 하한. 고속 기본25%에 모터 차동출력/증가 추세를 반영하고 저속에서 해제한다.
- brake_authority: 자세 진행/속도기준 감소/추력 하강을 조절하는0~1 배율. 낮으면 진행을 늦춘다.
- motor_min: 제어기가 받은 네 모터 중 최솟값. 실제 하한 포화 여부는 ULog allocator와 함께 확인한다.
- attitude_error_deg: 명령과 실제 quaternion 차이. 피치값 자체가 아니다.
- dob_frozen=1: 자세 추종/토크 여유가 나쁠 때 외란 추정 갱신을 잠시 멈춘 상태.
- 고도오차5m 또는 수직속도1m/s 및 예측 경계 조건은 조기 감속 사유다.
- 고도오차10m, 수직속도3m/s, forward_m>=2000 등은 제어 중단 조건이다.
- Low-speed level dwell complete; requesting Hold. 이후 stage0/nav4, command_active=0.
- stage0의 u=0은 출력 비활성 표시이며 영추력 송신이 아니다.

정상 인계: 수평속도0.5m/s 미만, 수직속도0.2m/s 미만, 고도오차0.3m 미만,
기울기5도 미만과 자세/추력 안정2초.
경계 초과/fault/feedback stale/hard envelope로 강제 Hold한 경우는 정상 통과가 아니다.
Hold 후 시뮬레이션 시계로30초 이상 관찰하고 최종 정지·거리·고도를 확인한다.
미세 위치유지 흔들림과 감속 중 지속적인 역주행은 구분한다.

정상 감속을 미리 요청:
~~~bash
ros2 service call /velocity_offboard/enable std_srvs/srv/SetBool '{data: false}'
~~~
즉시 Hold 요청:
~~~bash
ros2 service call /velocity_offboard/hold_now std_srvs/srv/Trigger '{}'
~~~
QGC 직접 Hold도 가능하며 즉시 전환은 완만한 감속을 보장하지 않는다.

## 9. 착륙·종료·로그 분석

QGC에서 직접 착륙/Disarm 후 터미널4→3→1→2 순서로 Ctrl+C.
~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh agent-stop
cat sitl/latest_run.txt
python3 verification/aero_support25/braking_authority/analyze_sitl.py "$(cat sitl/latest_run.txt)"
~~~
분석은 실제 Offboard 비행과 정상 Hold 기록을 요구한다.
controller.log/controller.yaml/manifest.json/px4_console.log/dynamics/ULog를 보관한다.
DDS 연결 복구는 지상 또는 Hold 상태에서:
~~~bash
python3 sitl/reconnect_dds.py --apply
bash sitl/run.sh status
~~~

## 개발 검증

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash verification/aero_support25/braking_authority/run.sh
bash verification/aero_support25/route1500_tests/adapter.sh
ROS_DOMAIN_ID=89 python3 verification/test_yaml_runtime.py
python3 verification/test_yaml_config.py
python3 verification/aero_support25/verify.py
~~~

지연·병진 외력 시험은 축약 모델이며 모터 토크 포화 검증과 다르다.
adapter는 ROS domain87 합성시험. 실제 SITL은 별도 분석 결과를 참고한다.
자동 SITL 검증 도구 sitl_verify.py는 격리 domain91/UDP8891/무 MAVLink에서 소프트웨어 기체만 이륙시킨다.
일반 사용자 시험은 위 QGC 수동 이륙 절차를 사용한다.
