> 실제 C++ 계산을 실행하려면 **PX4_Current_Control.slx**와 [CURRENT_SIMULINK_EXECUTABLE.md](CURRENT_SIMULINK_EXECUTABLE.md)를 사용하세요.

> 현재 제어기의 간단한 4블록 구조도는 [CURRENT_SIMULINK_GUIDE.md](CURRENT_SIMULINK_GUIDE.md)와 PX4_Current_Control_Overview.slx를 참고하세요. 아래 설명은 초기 v1 계산 모델에 대한 안내입니다.


> 버전 안내 (2026-12-04): ROS 2 실행 제어기는 이제 `controller/aero_thrust_altitude_controller.hpp`의 T022 공력 보정·감속 복귀 구현을 사용합니다. 기존 `PX4_ThrustAltitude_Offboard.slx`와 그 동등성 검증은 이전 v1 계산 모델을 대상으로 하며 새 구현과 동등하지 않습니다. 최신 실행 절차는 `SITL_재부팅_실행안내.md`를 따릅니다.

# C++ 제어기 Simulink 모델 사용법

파일: `\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\PX4_ThrustAltitude_Offboard.slx`

이 모델은 `controller/thrust_altitude_controller.hpp`의 알고리즘을 사용자가 읽고 따라갈 수 있도록 만든 **실행 가능한 블록 모델**이다. Simulink로 Raspberry Pi 코드를 자동 생성하는 구조는 아니다. 실제 실행 구현은 C++를 유지한다.

## 열기와 읽는 순서

최상위 화면은 **4개 단계**로 정리했다. 각 블록을 더블클릭하면 해당 단계의 실제 계산이 열린다.

| 단계 | 모델 내부 이름 | 하는 일 |
|---|---|---|
| 1. 입력과 상태 | `Input_and_State` | 목표 추력·고도·yaw와 PX4 상태를 읽고 좌표 변환, 입력 검사, 초기화를 수행 |
| 2. 고도 제어 | `Altitude_Control` | 고도 P → 목표 수직속도 → 수직속도 PI → 필요한 수직가속도 |
| 3. 자세·추력 목표 | `Attitude_and_Thrust_Target` | 수직 추력과 목표 추력으로 피치·quaternion을 계산하고 실제 자세 기준 보상 추력을 계산 |
| 4. 전환과 출력 | `Smooth_Transition_and_Output` | 약 10초 조건부 전환, 추력 변화율 제한, 적분 제한, 출력 유효성 및 상태 메모리 처리 |

굵은 연결선은 여러 신호를 묶은 **가상 버스**다. 제어 지연이나 새로운 필터를 추가한 것이 아니다. 아래로 돌아가는 한 줄은 기존 1샘플 지연 상태다.

두 번째 블록에서 `Height_P`, `Vertical_Speed_PI`를 열면 P/PI 계산을 일반 Simulink 블록으로 볼 수 있다. 세 번째 블록에는 `Vertical_Force_to_Pitch`, `Quaternion_Goal`, `Actual_Tilt_Compensation`이 있다. 복잡한 전환·보호 계산은 네 번째 블록 안에 모았다.

기존 계산 블록을 그대로 복사하고 계층과 연결 방식을 정리했다. C++ 제어기, 게인, 입출력 순서는 바꾸지 않는다. MATLAB Function 원본은 `simulink_src/*.m`에 있으며, 전체 제어기를 하나의 코드 블록으로 바꾼 구조는 아니다.

단순화 전 파일은 `simulink_src/archive/PX4_ThrustAltitude_BeforeSimplification.slx`에 보관한다. 상세 모델을 다시 만드는 소스는 `simulink_src/build_thrust_altitude_detailed.m`, 기본 4단계 모델 생성 명령은 `build_thrust_altitude_model`이다. 평소에는 루트의 `PX4_ThrustAltitude_Offboard.slx`만 열면 된다.

미리보기: `verification/simulink/controller_overview.png`.

## 입출력

| 포트 | 폭 | 의미 |
|---|---:|---|
| `thrust_body_sp` | 3 | 일반 멀티콥터 `[0,0,-u]` 정규화 목표 추력 |
| `height_sp` | 1 | 고정된 local 원점 기준 목표 고도, 위쪽 양수 m |
| `yaw_sp` | 1 | yaw rad, 북쪽 0 / 동쪽 +π/2 |
| `PX4_feedback` | 9 | `[time_s, sample_time_s, z_NED, vz_NED, qw, qx, qy, qz, estimate_valid]` |
| `reset` | 1 | 1인 샘플은 초기화만 수행, 다음 샘플부터 계산 |
| `initial_collective` | 1 | reset 시 직전 제어기의 정규화 총추력 |
| `q_d` 출력 | 4 | Hamilton wxyz, body FRD → NED |
| `thrust_body` 출력 | 3 | 전환 보상 또는 지정 추력 `[0,0,-u]` |
| `valid` 출력 | 1 | 계산 결과가 사용 가능한지. 0이면 명령 NaN, 송신 불가 |
| `phase_error` 출력 | 2 | `[phase,error]`, C++ enum과 같은 숫자 |
| `diagnostics` 출력 | 7 | `[v_up_sp,a_up_sp,u_vertical,u_comp,fraction,limited,paused]` |

`Controller_Memory`는 `Unit Delay`이며 C++ 클래스의 멤버 상태를 전달한다. 모델 workspace의 `initial_context`로 초기화된다. reset 포트의 초기화 샘플은 C++의 `reset()`에 해당하며, 그 샘플 자체는 유효한 `step()` 출력으로 취급하지 않는다.

## 실행과 설정

일반 Run은 제공된 합성 입력 재생을 실행한다. 새 MATLAB 세션에서 입력이 없으면 모델 InitFcn이 `load_thrust_altitude_demo.m`을 실행해 기본 입력을 준비한다. 실행 결과는 SimulationOutput의 `yout` Dataset에 저장된다.

```matlab
cd('\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity')
% WSL UNC 경로의 생성 캐시는 Windows 임시 폴더에 둔다.
Simulink.fileGenControl('set', ...
    'CacheFolder',fullfile(tempdir,'Px4_velocity_simulink','cache'), ...
    'CodeGenFolder',fullfile(tempdir,'Px4_velocity_simulink','codegen'), ...
    'createDir',true);
open_system('PX4_ThrustAltitude_Offboard.slx')
out = sim('PX4_ThrustAltitude_Offboard');
q = out.yout.getElement(1).Values;
thrust = out.yout.getElement(2).Values;
```

검증 파라미터는 C++ 실행이 내보낸 `verification/thrust_altitude_results/nominal_config.csv`에서 읽어 `ctl`, `cfg_vec`로 저장했다. 모델 workspace 안에도 값이 보존된다. `thrust_altitude_model_params.m`은 사람이 숫자를 두 번 복사하지 않도록 같은 C++ 설정을 읽는다. 그림의 게인·한계는 `ctl.*` 수식으로 표시된다.

C++ 설정을 바꾼 뒤 C++ 테스트를 재실행하고 모델을 다시 생성하면 두 구현이 같은 설정을 사용한다. 모델 workspace의 `ctl`만 단독으로 수정하면 MATLAB Function에서 쓰는 `cfg_vec`와 불일치할 수 있으므로, 구성 변경은 파라미터 생성 경로에서 함께 반영해야 한다.

```matlab
build_thrust_altitude_model      % .slx와 다이어그램 PNG 재생성
verify_thrust_altitude_model     % 9개 C++ 기록과 비교
```

빌더를 다시 실행하면 생성된 .slx를 덮어쓴다. 최상위 배치는 build_thrust_altitude_model.m, 세부 계산 블록은 simulink_src/build_thrust_altitude_detailed.m, MATLAB Function은 simulink_src의 해당 함수에 반영한다.

## 검증 결과와 범위

2026-12-04, MATLAB R2024a Update 8에서 4단계 단순화 모델을 생성·컴파일·렌더링하고 C++ 비교 검사를 다시 통과했다.

- C++ 테스트의 **실제 step 호출 직전 입력**과 출력을 CSV로 내보내 그대로 재생했다.
- 9개 시나리오 / 39,006 샘플.
- 모든 출력의 최대 절대 차이: 약 **2.89e-15**.
- `phase`, `error`, 제한/진행중지 플래그 및 NaN 마스크 일치.
- 시나리오: 정상 전환, 느린 자세 응답, 자세 정지, 고도 목표 변경, 추력 감소, 호버 모델 불일치, 불가능한 기울기 한계, 부족한 추력, 동쪽을 향해 기울어진 초기 상태.
- 상세 결과: `verification/simulink/cpp_simulink_comparison.json`.

이 검증은 **동일한 피드백 입력에 대한 제어기 구현 동등성**이다. Simulink가 T022 기체나 PX4 자세·각속도 제어기를 폐루프로 시뮬레이션한 것은 아니다. C++의 실비행 안정성이나 300~400 km/h 성능을 입증하지 않는다. ROS 2 송신 어댑터와 Gazebo 연결도 이 `.slx`에는 없다.

## 그림

- 고도 제어 단계 내부: `verification/simulink/Altitude_Control.png`
- 자세·추력 목표 단계 내부: `verification/simulink/Attitude_and_Thrust_Target.png`

- 전체 흐름: `verification/simulink/controller_overview.png`
- 고도 P: `verification/simulink/Height_P.png`
- 수직속도 PI: `verification/simulink/Vertical_Speed_PI.png`
- 추력/피치 환산: `verification/simulink/Vertical_Force_to_Pitch.png`
- 전환 상태: `verification/simulink/Transition_and_Settle.png`
- 실제 자세 보상: `verification/simulink/Actual_Tilt_Compensation.png`
- 추력 선택/변화율: `verification/simulink/Collective_Select_and_Slew.png`
- 적분 제한: `verification/simulink/Conditional_Integrator.png`

실행 환경과 두 T022 모델의 차이는 `ROS2_T022_ARCHITECTURE.md`에 별도로 기록했다.
