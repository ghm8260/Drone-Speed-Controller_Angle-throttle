# 현재 C++ 제어기를 실행하는 Simulink 모델

파일: PX4_Current_Control.slx (MATLAB R2024a, Normal simulation)

최상위는 목표·시험 조건 → 현재 C++ 제어기 → T022 기반 간략 동역학 → 결과,
아래쪽은 상태 피드백입니다. 제어기 블록을 열면 실제 계산 S-function과
고도/DOB, 추력/협조 제어, 거리/인계 준비 결과를 보는 하위 블록이 있습니다.

## 바로 실행하기

Windows MATLAB 명령 창:

    addpath('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\simulink_src\executable');
    result = run_current_control;

모델을 열고 실행한 다음 속도·고도 오차·추력·거리·DOB·제어 단계를 그래프로 표시합니다.
먼저 모델만 열려면:

    open_system('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\PX4_Current_Control.slx');

열린 모델에서 Run을 눌러도 계산됩니다. 결과 블록의 Scope 또는 SimulationOutput의
sim_state, sim_control, sim_supervisor에서 데이터를 확인할 수 있습니다.
비행을 시작하거나 ROS 2/PX4에 명령을 송신하지 않습니다.

## 실제로 같은 계산을 하는 범위

하위 px4_current_core S-function이 아래 원본 헤더를 직접 컴파일해 실행합니다.

    verification/aero_support25/controller/aero_thrust_altitude_controller.hpp
    verification/aero_support25/controller/thrust_altitude_controller.hpp

AeroController의 reset, step, beginRecovery를 그대로 사용하므로 고도 P/수직속도 PI,
적분 제한, 수직 DOB, 공력/CT(J), 속도 효율 예측, 거리 기반 감속,
동적 추력 하한, 자세·추력 변화율 제한 및 handover_ready 계산이 포함됩니다.
계산 블록을 더블클릭하면 원본 C++가 열립니다. 적분기·외란 추정·전환 상태는
인스턴스별로 유지되고, Simulink mdlUpdate에서 한 번만 확정됩니다.

전체 C++를 MATLAB Function이나 기본 연산 블록으로 다시 작성한 모델은 아닙니다.
현재 C++ 자체가 계산 구현이며, 하위 Scope 블록은 그 계산 결과를 관찰합니다.

설정 원본은 config/controller.yaml입니다. 모델 초기화 시 137개 값을 읽고,
ROS 2 node.cpp의 실제 설정 변환 구간에서 생성한 변환 코드로 FlightConfig를 구성합니다.
설정 변환을 수동으로 별도 복제하지 않습니다. YAML 파일은 수정하지 않았습니다.
소스가 변경되면 S-function을 다시 빌드합니다. 이미 계산한 결과를 재생해 출력하는
모델이 아니라, 매 샘플 원본 제어기 함수를 호출해 새 출력을 계산합니다.

## 동역학과 실제 PX4의 차이

제어기 계산은 원본과 동일하지만, 폐루프에 연결한 동역학은 기존 C++ 오프라인
검증 방식에 기반한 간략 모델입니다.

- 자세 1차 응답, 모터 1차 응답, 기존 forces()/CT(J) 계산, 속도·위치 적분.
- 공력 보조 25%, 모델 상수는 현재 YAML 값 사용.
- PX4 자세·각속도 루프, 토크/모터 배분, EKF, 센서 노이즈, DDS, 실제 Hold 동역학은 미포함.
- 모터 피드백은 네 모터가 같은 값인 시험용 피드백. 모터 포화/자세 제어 여유를 입증하지 않음.
- 외란 입력 기본값 0. Reduced_Dynamics 내부 Vertical_Disturbance는 위쪽 가속도 [m/s²].
- 로컬 시험 supervisor는 시작 기준 캡처, 고도/거리/시간 보호와 감속 요청을 처리.
  실제 ROS 2 진입 프라이밍, 데이터 수신 신선도 검사 및 모드 ACK를 재현하지 않음.
- handover_ready 또는 invalid에서 시험 종료. 실제 PX4 Hold 복귀 성공을 뜻하지 않음.

실제 PX4·T022의 동역학/모터 배분과 Hold 복귀 평가는 기존 Gazebo SITL을 계속 사용합니다.

## 간략 시험의 시작 상태 변경

MATLAB에서 다음 값을 설정한 뒤 다시 실행합니다.

    PV_plant = [60, 0, 0.25];
    result = run_current_control;

순서: 시작 고도 [m], 시작 yaw [rad], 자세 응답 시정수 [s].
현재 capture_height_on_start=true, capture_yaw_on_start=true이므로 이 상태에서
고도·기수 기준을 캡처합니다. 제어 파라미터는 계속 YAML에서 바꿉니다.

## 동일 계산 검증

WSL g++로 원본 AeroController를 직접 호출해 만든 기준 출력과, Windows Simulink
S-function 출력을 같은 입력에서 비교했습니다. 14개 시나리오, 17,544 샘플,
48개 출력 전체를 비교하며 NaN 마스크도 검사합니다.

포함: 정상 가속·감속, 수직 외란, 다른 yaw, 시각 불연속, 오래된 상태, 잘못된 quaternion,
경사 한계, 잘못된 추력 요청, 무효 추정 상태, 잘못된 모터 값, 자세 제어 여유 부족,
인계 준비, 전환 시간 초과, 잘못된 초기 추력.
전체 모델 반복 실행의 초기화 재현성 및 두 시작 고도/yaw의 폐루프 시험도 확인합니다.

결과:
    verification/simulink/current_executable/replay_comparison.json
    verification/simulink/current_executable/closed_loop.json
    verification/simulink/current_executable/closed_loop.png

다시 검증하려면 먼저 WSL에서:

    cd ~/Px4_velocity
    python3 simulink_src/executable/prepare_runtime.py
    g++ -std=c++17 -O2 -Iverification/aero_support25/controller -Isimulink_src/executable simulink_src/executable/make_replay.cpp -o simulink_src/executable/make_replay
    ./simulink_src/executable/make_replay simulink_src/executable/config_values.txt verification/simulink/current_executable

Windows MATLAB:

    addpath('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\simulink_src\executable');
    verify_current_control

수치 허용 오차는 절대 1e-8 + 상대 1e-9이며, 정상/고장 판정 등 이산 출력은
차이가 나면 통과하지 않습니다. 재생 시험은 내부 계산 검증이며 실제 비행 안전성 증명이 아닙니다.

## 파일·빌드 구성

- PX4_Current_Control.slx: 실행 모델.
- simulink_src/executable/build_current_control.m: 모델 생성.
- px4_current_setup.m: YAML 읽기, 실제 설정 변환 생성, 빌드 및 환경 준비.
- px4_current_core.cpp / core_runtime.hpp: 원본 C++ 계산과 로컬 시험 supervisor.
- px4_reduced_plant.cpp / reduced_plant.hpp: 간략 동역학 시험 블록.
- prepare_runtime.py: YAML/ROS 설정 변환/입출력 스키마 내보내기.
- generated_config.hpp, generated_output.hpp, runtime_profile.json, config_values.txt: 자동 생성물.
- make_replay.cpp / verify_current_control.m: 원본 계산 기준 생성 및 Simulink 비교.
- run_current_control.m: 실행 및 그래프.

이 PC에서는 설치되어 있던 MSYS2 UCRT64 GCC 15.2로 MEX를 빌드하고 R2024a에서
실행 검증했습니다. MathWorks의 R2024a 공식 지원 컴파일러 목록과는 구분됩니다.
컴파일러 PATH 변경은 MATLAB 프로세스 안에서만 적용합니다.
다른 PC에서는 해당 환경 또는 MATLAB에서 지원하는 C++ 컴파일러가 필요합니다.

MEX와 Simulink 캐시는 Windows 임시 폴더의 Px4_velocity_current_mex에 생성합니다.
Fast Restart/Operating Point 저장·복원 및 Simulink Coder 비행 코드 생성은 이 구성의 지원 범위가 아닙니다.
현재 WSL 위치는 /home/ghm8260/Px4_velocity이고 Windows MATLAB은 UNC 경로로 접근합니다.

기존 구조 설명용 PX4_Current_Control_Overview.slx와 초기 v1 모델은 보존했습니다.
