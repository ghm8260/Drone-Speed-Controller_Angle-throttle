> 실제 C++ 계산을 실행하려면 **PX4_Current_Control.slx**와 [CURRENT_SIMULINK_EXECUTABLE.md](CURRENT_SIMULINK_EXECUTABLE.md)를 사용하세요.

# 현재 제어기 — 간단한 Simulink 구조도

PX4_Current_Control_Overview.slx를 열면 다음 네 블록만 보입니다.

**목표·시작 조건 → Offboard 제어기 → PX4 + T022 동역학 → 비행 결과**

아래쪽 선은 상태 피드백입니다. 각 블록을 더블클릭하면 내부 흐름이 열립니다.
제어기와 동역학 내부도 각각 네 블록으로 묶었습니다. 더 아래의 설명 블록에는
역할과 C++ 구현 위치가 적혀 있습니다.

## 파일 열기

Windows MATLAB 명령 창에서:

    open_system('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\PX4_Current_Control_Overview.slx');

WSL 탐색기에서 같은 파일을 더블클릭해도 됩니다. MATLAB R2024a에서 작성했습니다.

## 어디까지 구현된 파일인가

이 .slx는 **현재 C++ 제어기의 구조를 설명하는 Simulink 라이브러리**입니다.
수치 연산 블록으로 C++ 전체를 이식한 모델이나 실행 가능한 폐루프 시뮬레이터는 아닙니다.
화살표는 관련 신호를 묶은 개념적 연결이며 실제 Simulink Bus 정의가 아닙니다.
Run으로 비행을 재현하지 않습니다. 실제 시험은 기존 ROS 2 + PX4 + Gazebo를 사용합니다.

현재 ROS 2 C++ 제어기, YAML 설정 및 T022 동역학은 변경하지 않았습니다.
초기 버전 PX4_ThrustAltitude_Offboard.slx도 보존했습니다. 초기 모델은
현재 협조 제어/DOB/감속 로직과 동일한 계산 모델이 아닙니다.

## 표시한 주요 내용

- 총추력 목표/상한 85%, 공력 보조 계수 25%.
  공기속도에 수직인 공력 성분 축소이며 모든 항력을 25%로 바꾼다는 뜻이 아닙니다.
- QGC에서 원하는 고도까지 이륙한 뒤 안정된 Hold에서 enable하면 고도·기수·위치를 캡처.
- 고도 P → 수직속도 PI와 수직 외란 보상, 자세·추력 협조 전환.
- 가속은 지정 총추력을 기본 입력으로 사용. 감속은 수평속도 목표도 사용.
- 감속 시 미래 속도/도달 가능한 추력 예측, 동적 추력 하한, 모터 제어 여유 반영.
- 계획 감속 1,700 m, 거리 경계 2,000 m. 보호/정지 거리 판단으로 조기 감속 가능.
- 고도 오차 5 m 조기 감속, 10 m Offboard 중단.
- PX4는 자세·각속도 제어 및 모터 배분을 계속 담당. 정상 정지 후 Hold 인계.

## 그림과 생성 소스

- verification/simulink/current_control_overview.png: 전체 구조
- verification/simulink/current_controller_detail.png: Offboard 내부
- verification/simulink/current_dynamics_detail.png: PX4·T022 내부
- verification/simulink/current_overview_verification.json: 저장 후 재열기/구조 검사
- simulink_src/build_current_control_overview.m: 도식 생성 스크립트
- simulink_src/current_control_snapshot.json: YAML 값 및 소스 해시의 생성 시점 기록

설정 원본은 계속 config/controller.yaml 하나입니다. JSON/SLX에서 설정을 바꾸어도
제어기에 적용되지 않습니다. 설정 변경 후 도식의 표시 숫자를 갱신하려면:

WSL:

    cd ~/Px4_velocity
    python3 simulink_src/update_current_control_snapshot.py

Windows MATLAB:

    addpath('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\simulink_src');
    build_current_control_overview
    open_system('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\PX4_Current_Control_Overview.slx');

이 명령은 도식과 PNG를 다시 생성합니다. 제어기 코드가 변경된 경우에는 생성 스크립트의
설명/블록 구성도 실제 코드와 대조해 갱신해야 합니다. C++에서 블록을 자동 추출하지 않습니다.
