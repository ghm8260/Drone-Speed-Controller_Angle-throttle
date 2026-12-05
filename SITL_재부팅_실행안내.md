# 재부팅 후 T022 시험 — 1500m 가속 / 2000m 이내 감속·Hold

작업 위치는 WSL Ubuntu-22.04의 /home/ghm8260/Px4_velocity.
추력 목표/상한80%, 공력25%, T022 동역학·CT(J)·모터 계수는 유지한다.
enable 위치와 당시 기수 방향 기준으로 1500m에서 계획 감속, 2000m는 전체 경계다.
정지거리 예산 부족/고도·수직속도 보호가 먼저 발생하면 계획점 이전에도 감속한다.
기준 고도는 QGC에서 사용자가 올린 실제 고도를 enable 때 캡처한다.

협조 전환·수직 외란 보상 제어기 빌드 완료. 개선 브랜치 feature/coordinated-transition-dob.
오프라인 비교41조건, 지연·모델 민감도24조건, 합성 ROS2 인계81검사 통과.
0.5초 자세 지연의 동일 모델에서 280km/h 도달11.53→10.15초, 최대고도오차0.872→0.217m.
기본모델 최고약289.3km/h. 300~350km/h 도달 결과가 아니다.
24조건 중 큰 명령 지연1조건은 거리 보호로1448m에서 조기감속했다. 1500m까지 가속을 강제하지 않는다.
실제 새 Gazebo/PX4 비행과 Hold 이후 정지는 아래 절차로 확인해야 한다.
고도 허용 범위는 지면/장애물 여유를 자동 보장하지 않는다.

## 0. Windows 재부팅 후

QGC 실행. PowerShell에서:
~~~powershell
wsl.exe -d Ubuntu-22.04
~~~
열린 Ubuntu 셸:
~~~bash
cd ~/Px4_velocity
code .
~~~
VS Code 왼쪽 아래 WSL: Ubuntu-22.04 확인. 이후 각각 별도 WSL bash 터미널이다.

## 1. 터미널 1 — 새 시험 준비

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
python3 sitl/controller_config.py
python3 sitl/prepare.py prepare
cat sitl/latest_run.txt
~~~
기존 PX4/Gazebo 실행 중에는 prepare하지 않는다.
이 명령이 새 실행 파일과 YAML을 새 시험 폴더로 복사하므로 이전 시험 폴더를 재사용하지 않는다.
준비 출력에서 collective=0.80, cap=0.80, planned_brake=1500m, forward_limit=2000m 확인.

설정 원본은 config/controller.yaml 한 곳:
~~~yaml
    coordinated_transition_enabled: true
    vertical_dob_enabled: true
    transition_duration_s: 5.0
    attitude_rate_deg_s: 25.0
    thrust_slew_per_s: 0.30
    planned_brake_distance_m: 1500.0
    forward_distance_limit_m: 2000.0
    target_collective: 0.8
    thrust_max: 0.8
    aero_perpendicular_force_scale: 0.25
    recovery_height_trigger_m: 5.0
    maximum_height_error_m: 10.0
    recovery_deceleration_mps2: 12.0
    recovery_acceleration_limit_mps2: 14.0
    recovery_attitude_rate_deg_s: 60.0
    recovery_thrust_slew_per_s: 0.6
    recovery_tracking_time_s: 0.35
    recovery_lead_max: 2.0
    distance_braking_deceleration_mps2: 10.5
    distance_response_time_s: 0.5
    distance_margin_m: 50.0
~~~
계획점과 전체 경계는 별도 값이다. 전체 경계는 계획점보다 커야 한다.
YAML 변경은 다음 prepare/제어기 시작에 적용된다. 비행 중 자동 반영하지 않는다.

## 2. 터미널 2 — DDS Agent

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh agent
~~~
UDP8888, ROS_DOMAIN_ID=86. 다른 프로젝트의 노드를 함께 실행하지 않는다.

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
QGC 연결을 확인한다. PX4의 pxh>에서:
~~~text
param show FD_FAIL_P
param show FD_FAIL_P_TTRI
~~~
각각80 /0.3. 기존 termination circuit breaker 설정은 유지했다.
UXRCE_DDS_PTCFG=2, ROS domain86, loopback UDP를 사용한다.

## 5. 터미널 4 — 제어기

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
bash sitl/run.sh controller
~~~
output DISABLED, height_mode=capture_on_enable, u=0.800, forward_limit=2000.0m 확인.
자동 arm/이륙/Offboard 시작은 하지 않는다.

## 6. 터미널 5 — 설정·피드백 확인 후 QGC 이륙

~~~bash
cd ~/Px4_velocity
source sitl/env.sh
timeout 12s ros2 param get /velocity_offboard planned_brake_distance_m --no-daemon
timeout 12s ros2 param get /velocity_offboard forward_distance_limit_m --no-daemon
timeout 12s ros2 param get /velocity_offboard coordinated_transition_enabled --no-daemon
timeout 12s ros2 param get /velocity_offboard vertical_dob_enabled --no-daemon
timeout 12s ros2 param get /velocity_offboard transition_duration_s --no-daemon
bash sitl/run.sh status
~~~
1500 /2000 /true /true /5, feedback=1 확인.
응답이 없으면 다음 단계로 넘어가지 말고 터미널2~4의 프로세스와 domain을 확인한다.

QGC에서 원하는 고도로 직접 이륙한 뒤 안정 Hold를 만든다.
시작 조건: Armed/공중, nav=4, 수평·수직속도 각각0.5m/s 이하, 기울기10도 이하,
유효한 피드백 및 PX4 failsafe 없음. 20m로 맞출 필요는 없다.

~~~bash
ros2 service call /velocity_offboard/enable std_srvs/srv/SetBool '{data: true}'
~~~
reference height와 Captured height reference를 확인한다.
60m에서 시작하면 고도 조기감속55/65m, 제어중단50/70m.
고도는 PX4 local -z이므로 QGC 표시 기준과 다를 수 있다.
2초 priming 동안 기준에서0.5m 이상 움직이면 취소된다.
success=True는 요청 수락이며 실제 진입은 stage=3/nav=14로 확인한다.

## 7. 가속·감속·정상 Hold 판정

- stage1→2→3, nav14: Offboard 진입.
- u=0.8 목표, 조건부5초 전환. 가속 자세25deg/s, 추력0.30/s.
  조건부 시간은 실제80% 도달 보장시간이 아니다. 자세 추종·고도·수직속도에 따라 더 걸린다.
- coordination_scale=1은 정상 전환, 0.5/0은 예측 고도·수직속도에 따라 자세 진행을 제한한 상태.
- transition_h_prediction은0.2초 후 예측 고도오차(m), modeled_u는 모터 지연을 반영한 추력 추정값.
- vertical_disturbance는 위쪽이 양수인 추정 가속도(m/s²). 최대±1.5, 필터0.7초.
  측정 외력이 아니며 모델·추정 오차도 포함한다. 실제 출력 추력은 u로 확인한다.
- h_ref와 시작 위치/기수 방향은 고정. remaining_m은2000-forward_m.
- planned_brake_m=1500, forward_m 약1500에서 Controlled recovery: planned braking distance reached.
- stage4/phase5: 감속. 이때만 자세60deg/s, 추력0.6/s와 제한된 자세 선행 보상을 사용한다.
- 추력은 실제 자세로 고도 유지에 필요한 값으로 조절하며 감속 중에는80% 고정이 아니다.
- remaining_m<=stopping_m이면 계획점 이전에도 forward distance stopping budget 사유로 감속한다.
- tracking_lag_s는 추정 자세 지연, stopping_extra_m은 초과 지연 여유.
- brake_stop_time_s는 저속 감속 시간상수이며 기본3초 이상.
- 고도오차5m 또는 수직속도1m/s 이상·예측 고도 경계 초과 시 조기 감속.
- 고도오차10m 또는 수직속도3m/s 초과, forward_m>=2000이면 제어 중단/조건부 Hold.
- 40초는 예비 종료조건. 조건이 나쁘면1500m 전에 이 조건이 먼저 작동할 수 있다.
- Low-speed level dwell complete; requesting Hold. 이후 stage0/nav4, command_active=0 확인.

정상 인계는 수평속도0.5m/s 미만, 수직속도0.2m/s 미만, 기준고도오차0.3m 미만,
기울기5도 미만과 자세/추력 안정2초를 요구한다.
오프라인 인계 준비시 속도는 약0.25m/s였으며 완전 정지와 같지 않다.
QGC/PX4 Hold에서 최종 정지하는지 별도로 확인한다.
경계 초과, fault, feedback stale, hard envelope로 강제 Hold한 경우는 정상 시험 통과가 아니다.
stage0의 u=0은 출력 비활성 표시이며 영추력 송신이 아니다.

정상 감속 복귀를 미리 요청하려면:
~~~bash
ros2 service call /velocity_offboard/enable std_srvs/srv/SetBool '{data: false}'
~~~
감속을 기다리지 않고 즉시 Hold 요청:
~~~bash
ros2 service call /velocity_offboard/hold_now std_srvs/srv/Trigger '{}'
~~~
QGC 직접 Hold도 가능하다. 즉시 Hold는 완만한 감속을 보장하지 않는다.

## 8. Hold 관찰·착륙·종료

Hold 복귀 후 시뮬레이션 시계로 최소30초 관찰하고 로그를 남긴다.
최종속도, 2000m 미초과, 고도 오차, 역방향 이동, 모터별 포화/자세 추종을 확인한다.
사용자가 QGC로 착륙/Disarm한 뒤 터미널4→3→1→2 순서로 Ctrl+C.
~~~bash
bash sitl/run.sh agent-stop
cat sitl/latest_run.txt
~~~
시험 폴더의 controller.log, controller.yaml, manifest.json, px4_console.log,
dynamics/와 ULog를 보관한다.

DDS 연결만 복구할 때는 지상 또는 이미 Hold 상태에서:
~~~bash
cd ~/Px4_velocity
source sitl/env.sh
python3 sitl/reconnect_dds.py --apply
bash sitl/run.sh status
~~~
Offboard 중에는 재연결 도구가 거부한다.

## 오프라인 재검증

~~~bash
cd ~/Px4_velocity
bash verification/aero_support25/coordinated_dob/run.sh
bash verification/aero_support25/braking_transition/run_production_matrix.sh
bash verification/aero_support25/route1500_tests/adapter.sh
source sitl/env.sh
ROS_DOMAIN_ID=89 python3 verification/test_yaml_runtime.py
python3 verification/test_yaml_config.py
python3 verification/aero_support25/verify.py
~~~
어댑터는 별도 ROS domain87 합성시험이다. 실제 PX4/Gazebo를 시작하지 않는다.
상세 결과: verification/aero_support25/coordinated_dob/검증결과.txt.
기존 Simulink SLX는 최신 효율예측·거리감속·이번 감속 변경을 반영하지 않는다.
