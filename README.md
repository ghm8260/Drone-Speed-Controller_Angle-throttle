# Drone Speed Controller — Angle / Throttle

## v261216 · S2 천이 제어기

실행용 [AeroController](verification/aero_support25/controller/aero_thrust_altitude_controller.hpp)에 2단계 천이 제어를 반영했다.
[AMAX 2차원 추력표](verification/aero_support25/controller/propulsion_lut.hpp)와 [실시간 추력 및 전체 항력 보정](verification/aero_support25/controller/feedback.hpp)을 함께 사용한다.

- 현재 YAML에서 피치 제한은 0.2초 뒤의 가용 추력과 수평속도를 기준으로 계산한다. 쓰로틀 변화율과 모터 응답 지연을 반영한다.
- 0.6초 동안 15개 시점의 고도 편차와 수직속도를 예측한 뒤 진행률 100%, 50%, 0% 중 하나를 선택한다. 3단계의 추가 탐색은 사용하지 않는다.
- 천이 완료 후 속도 우선 모드, 감속 및 Hold 인계 규칙과 기존 YAML 설정은 유지했다. 시험본의 CSV 기록은 기본 제어기에서 실행하지 않는다.

### 빌드 및 확인

- ROS 2 없이 C++17 환경에서 `bash verification/aero_support25/check_s2.sh`로 회귀 검사를 실행한다.
- 기존 WSL·ROS 2 시뮬레이션 환경에서 `bash sitl/build.sh`로 기본 의존성을 준비한 후 `bash verification/aero_support25/build.sh --s2`로 실행용 제어기를 빌드한다. 기존 설치에서는 후자만 재실행할 수 있다.
- 이전에 만든 실행 폴더는 당시 바이너리를 사용한다. S2 시험과 동일한 추진 모델의 새 스냅샷을 만들 때는 `python3 sitl/prepare.py prepare --plant amax2826`을 사용한다. 옵션을 생략하면 기존 기본 동역학 모델을 사용한다. [추진 모델 설명](sitl/plants/amax2826/README.md)
- [단계별 시험 코드](verification/transition_stages_20261216)는 이전 실험의 기록이다. 실험별 원시 로그, 빌드, 결과 보고서 및 로컬 기준 비행은 Git에 포함하지 않는다. 시험 스크립트는 당시의 기준 파일과 해시에 의존한다.

세 가지 자세 응답 지연 조건에서 총 3,300주기의 명령과 상태를 보관한 S2 시험본과 대조했다. 통합 후의 검증 범위는 빌드와 오프라인 시험이다. 이전 SITL 시험 중 회전수 경고 기준 초과와 제어 주기·피드백 지연이 관찰됐다. 실기 운용은 검증하지 않았다.

| 위치 | 현재 역할 |
|---|---|
| config/controller.yaml | 사용자 설정 단일 원본 |
| verification/aero_support25/controller/ | 실제 실행 C++ 제어기 |
| verification/aero_support25/ros2/velocity_offboard/ | 실제 실행 ROS2 어댑터 |
| verification/aero_support25/plugins/ | 공력25%·총추력 상한85% 플러그인 |
| sitl/ | 빌드·실행·DDS·시험 스냅샷 |
| baselines/sitl-2026-12-05/ | 검증 기준 모델·대표 실측 로그·의존성·해시 |
| controller/, ros2/ | 초기 기준 코드; 빌드/기준 해시 검증에 사용 |
| PX4_ThrustAltitude_Offboard.slx | 초기 설명 모델; 최신 실행 C++와 동등하지 않음 |

- 실행: [재부팅 후 터미널별 안내](SITL_재부팅_실행안내.md)
- 기준 버전·복원: [Git 기준 버전 안내](GIT_BASELINE.md)
- 다음 개발 범위: [협조 제어·외란 보상 계획](NEXT_CONTROL_PLAN.md)

아래 내용은 초기 설계 이력이다. 현재 실행 경로·값은 위 표와 중앙 YAML을 따른다.

---


> 버전 안내 (2026-12-04): ROS 2 실행 제어기는 이제 `controller/aero_thrust_altitude_controller.hpp`의 T022 공력 보정·감속 복귀 구현을 사용합니다. 기존 `PX4_ThrustAltitude_Offboard.slx`와 그 동등성 검증은 이전 v1 계산 모델을 대상으로 하며 새 구현과 동등하지 않습니다. 최신 실행 절차는 `SITL_재부팅_실행안내.md`를 따릅니다.

# 추력 지정 + 고도 유지 Offboard 제어기 초안

**현재 작업 위치: WSL Ubuntu-22.04의 /home/ghm8260/Px4_velocity (~/Px4_velocity).**
Windows의 기존 작업 폴더는 이전·검증 후 삭제했다. VS Code WSL에서 cd ~/Px4_velocity 후 code .로 연다.
Windows MATLAB에서는 \\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity 경로로 접근한다.

**WSL Gazebo 실행:** [재부팅 후 터미널별 실행 안내](SITL_재부팅_실행안내.md). tracking T022의 모터 추력 계수 `0.00001781`과 해당 모델의 공력·추력 변환을 사용한다. `ros2/velocity_offboard`에 SITL용 ROS 2 C++ 어댑터를 추가했다. 시작은 비활성이며 QGC 이륙·Hold 후 별도 enable 명령을 사용한다. 자동 arming/이륙 기능은 없다.

**Simulink 최상위 4단계로 단순화:** `PX4_ThrustAltitude_Offboard.slx`. 블록 읽는 순서와 실행·검증은 [SIMULINK_GUIDE.md](SIMULINK_GUIDE.md), 사용자가 지정한 ROS 2/Raspberry Pi 5/WSL Gazebo/Windows QGC 구성과 T022 두 사본의 차이는 [ROS2_T022_ARCHITECTURE.md](ROS2_T022_ARCHITECTURE.md)를 참고한다.

2026-12-04. 사용자가 지정한 `thrust_body`와 목표 고도를 받아 `q_d`를 만드는 **C++17 제어기 초안**이다. 순수 코어에는 통신이 없고, 새 ROS 2 어댑터가 메시지 수신·Offboard 송신·모드 전환을 담당한다. 300~400 km/h 고속 비행이나 실제 PX4 폐루프 안정성을 검증한 결과물이 아니다.

## 폴더를 읽는 순서

작업 루트는 `/home/ghm8260/Px4_velocity`다. 평소에는 아래 네 위치부터 보면 된다.

| 위치 | 용도 | 직접 볼 파일 |
|---|---|---|
| `controller/` | 실제 C++ 제어 알고리즘 | `thrust_altitude_controller.hpp` |
| `ros2/velocity_offboard/` | PX4 상태 수신, Offboard 송신, 시작·중단 감독 | `src/node.cpp`, `config/t022.yaml` |
| 루트 `.slx`와 `simulink_src/` | C++ 계산을 읽기 쉽게 표현한 Simulink 모델과 함수 원본 | `PX4_ThrustAltitude_Offboard.slx` |
| `sitl/` | WSL Gazebo·PX4·ROS 2 빌드와 실행 | `env.sh`, `build.sh`, `prepare.py`, `run.sh` |

루트의 MATLAB 스크립트도 역할이 나뉜다. build_thrust_altitude_model.m은 모델 생성, load_thrust_altitude_demo.m은 예시 입력 준비, thrust_altitude_model_params.m은 검증 설정 로딩, verify_thrust_altitude_model.m은 C++ 비교 검사다. 평소 블록도만 볼 때는 .slx를 열면 된다.

나머지는 실행 결과와 검증 자료다.

- `verification/`: C++·ROS 2·Simulink 비교 검사, CSV, 블록도 이미지. `verification/simulink/controller_overview.png`가 현재 모델 미리보기다.
- `sitl/runs/`: 시험별 모델·설정 사본과 로그. `sitl/latest_run.txt`가 현재 시험 폴더를 가리킨다.
- `sitl/ros_build`, `sitl/plugin_build`, `sitl/install`: 생성된 빌드 결과와 설치 파일이다. 제어기 설정을 수정하는 위치가 아니다.
- `sitl/generated`, `sitl/vendor`: 현재 PX4 메시지와 tracking 플러그인에서 가져온 빌드 입력이다.
- `sitl/colcon_log`, `sitl/ros_logs`: 빌드·ROS 로그다.
- `.migration/`: Windows에서 WSL로 옮길 때의 해시 검증, 이전 빌드와 원본 기록 보관용이다. 현재 제어기 실행에는 사용하지 않는다.
- `simulink_src/archive/`: 단순화 전 모델과 상세 모델 보관용이다.

제어기 값은 `ros2/velocity_offboard/config/t022.yaml`, 시뮬레이션 명령은 `SITL_재부팅_실행안내.md`, 블록도 설명은 `SIMULINK_GUIDE.md`를 확인한다. Simulink는 이해·비교 검증용이며 Gazebo·ROS 2 실행 시 필수 프로그램은 아니다.

## 채택한 제어 구조

사용자 설정:

- `Config.hover_thrust`: 해당 기체의 정규화 호버 추력. 현재 예시는 0.5.
- `Request.thrust_body`: 목표 정규화 추력. 일반 멀티콥터 `[0, 0, -u]`만 지원. 현재 테스트 예시는 `[0, 0, -0.8]`.
- `Request.height_m`: 고정된 local 기준의 목표 고도. 위쪽 양수.
- `Request.yaw_rad`: 유지할 진행 방향/yaw. 북쪽 0, 동쪽 +π/2. 횡방향 경로 제어는 없음.
- `Config`: 기울기·추력 한계, 변화율, 고도·수직속도 게인, 전환 시간과 완료 조건.

모든 기본값은 합성 시험용이다. 호버 추력이나 모터 추력 곡선을 실기에서 식별한 값으로 간주하면 안 된다. 설정은 `Config`를 수정해 `Controller(config)`에 전달한다. 목표값은 매 호출의 `Request`로 넣는다.

```text
목표 고도 → 고도 P → 수직속도 PI → 필요한 수직 추력
                                            ↓
목표 thrust_body ──────────────────→ 목표 피치 계산 → q_d
                                            ↓
전환 중: 실제 자세로 추력 보상 + 변화율 제한 → thrust_body
전환 완료 후: 지정한 추력 유지, 고도는 피치로 제어
```

고도 유지 피드백은 커스텀 제어기에 있다. PX4 attitude Offboard는 목표 자세를 추종하고 내부 각속도 제어·할당기를 유지하는 인터페이스이며, 위치/고도 루프를 자동 제공하지 않는다.

## 초기 약 10초 전환 제안

**시간만으로 전환을 끝내지 않는다.** 이륙 후 이미 안정된 비행 상태에서 시작한다고 가정한다.

1. `reset(state, initial_collective)`에 현재 자세와 직전 제어기의 총추력 명령을 넘겨 초기 출력 연속성을 확보한다.
2. 목표 추력에서 고도를 지탱할 평형 피치를 계산한다.
3. 현재 자세에서 목표 자세로 약 10초간 5차 smoothstep을 사용해 이동한다. 추가로 quaternion 회전 속도를 제한한다.
4. 이 동안 목표 기울기가 아니라 **측정된 실제 자세의 수직 투영**에 맞춰 추력을 보상한다. 기체가 아직 수평이면 곧바로 큰 추력을 내지 않는다.
5. 실제 자세가 명령을 따라오지 않거나 고도 오차·수직속도가 진행 조건을 벗어나면 전환 진행 시간을 멈춘다. 고도 제어와 추력 보상은 계속 계산한다.
6. 전환 진행이 완료돼도 자세 오차·고도 오차·수직속도·추력 차이가 작다는 조건이 일정 시간 이어진 후에만 `Holding`으로 넘어간다.
7. `Holding`에서는 사용자 추력을 유지하고 피치를 이용해 고도를 제어한다. 새 추력 목표 또는 새 yaw 목표가 들어오면 다시 연동 전환한다.

10초는 설정 가능한 기준 시간이며, 준비되었다고 10초 이전에 자동 단축하지 않는다. 자세 응답이 느리면 늘어난다. 예시 안정 확인 시간은 추가 1초다. 총 전환 제한시간 40초를 넘으면 `Fault`를 반환하며, 목표 추력을 강제로 적용하지 않는다.

호버에서 순간적으로 목표 추력을 주는 방법, 목표 자세만 보고 추력을 계산하는 방법, 고정 10초 후 무조건 추력 보상을 끄는 방법은 이 초안에 사용하지 않았다.

## 계산과 좌표계

- 입력 `State.q_body_to_ned`, 출력 `q_d`: Hamilton `[w,x,y,z]`, body FRD → NED 회전.
- 입력 `height_m = -vehicle_local_position.z`, `vertical_speed_mps = -vehicle_local_position.vz`.
- local 원점이 바뀌거나 EKF가 reset되면 이 변환만으로 연속성을 보장할 수 없다. 실제 어댑터에서 reset 처리가 필요하다.
- 피치는 전방으로 숙일 때 음수. 목표 롤은 0. yaw를 포함해 quaternion을 생성한다.
- 측정 자세 보상은 `c = R(2,2)`를 사용한다. 이는 롤도 포함한 실제 추력축의 수직 투영이다.

고도·수직속도 루프는 다음을 계산한다.

```text
v_up_sp = limit(K_h * (h_sp - h))
a_up_sp = limit(K_v * (v_up_sp - v_up) + I_v)
u_vertical = u_hover * (1 + a_up_sp / g)
pitch_goal = -acos(clamp(u_vertical / u_requested, cos(tilt_max), 1))
u_compensated = u_vertical / R_actual(2,2)
```

전환 중 `u_compensated`를 추력 한계와 slew 한계 내에서 사용한다. 따라서 순간적으로 사용자 목표와 다를 수 있고, 고도 보정 때문에 목표보다 커질 수도 있다. 완료 후에는 `u_requested`를 사용한다. 모터별 출력 고정을 의미하지 않으며 실제 발생 추력도 일정하다고 보장하지 않는다.

`u_hover` 기반의 선형 추력 모델은 초안의 가정이다. 배터리, 프로펠러 전진 유입, 기체 공력에 따른 변화는 고속 모델로 추가해야 한다. 고도 PI가 작은 편차를 보정하는 것과 고속 공력의 안정성을 입증하는 것은 다르다.

가속도·피치·전환 추력 한계로 더 이상 요구를 실현하지 못할 때 해당 방향의 적분 누적을 막는다. 근수평 추력축에서의 나눗셈을 피하도록 측정 기울기 범위를 제한한다. 예시 기울기 한계와 정규화 최대추력 0.9는 실제 안전한 값이나 모터 토크 여유를 입증한 값이 아니다.

## 상태 및 출력 계약

| 상태 | 의미 |
|---|---|
| `Uninitialized` | reset 전. 사용 가능한 명령 없음 |
| `Transition` | 자세를 부드럽게 전환하며 실제 자세로 추력 보상 |
| `Settling` | 목표 자세 부근에서 안정 조건의 연속 만족 확인 |
| `Holding` | 요청한 총추력을 유지하고 고도를 피치로 제어 |
| `Fault` | 입력/시간/기울기/전환 실패. 명시적 reset까지 유지 |

`Output.valid=false`일 때 명령 배열은 NaN이며 **절대로 송신하면 안 된다**. 0 추력 명령으로 대체하지 않는다. `valid=true`는 계산 결과의 유효성이지 실비행 승인이나 물리적 달성 가능성 보장이 아니다. `angle_or_thrust_limited`, `progress_paused`, `transition_fraction`을 별도로 제공한다.

계산에 필요한 고도·수직속도·자세 유효성 및 데이터 나이와 호출 간격을 검사한다. 이 입력들은 같은 시간 기준으로 정렬되어 있어야 한다. 여기의 단일 sample timestamp 검사만으로 실제 센서 간 동기화가 해결되는 것은 아니다.

추력이 너무 작거나 기울기 제한 때문에 해당 추력으로 고도를 유지할 수 없으면 전환 완료를 허용하지 않는다. `Holding` 중 물리적으로 불가능한 요구가 생기면 제한 플래그를 반환하지만, 별도의 복귀·감속·비상 모드 선택은 구현하지 않았다. 실제 통신 어댑터는 estimator reset, 모터/할당기 포화, 배터리, 고도·하강률 한계, 통신 손실 등 운용 상태를 추가로 감독해야 한다. attitude Offboard heartbeat만으로 외부 고도 피드백의 정상 상태가 보장되지는 않는다.

현재 `Request`는 전환 동안 일정한 목표를 유지하는 사용법이다. 매 샘플 다른 추력/yaw 목표를 보내면 전환이 반복 재시작된다. 연속 조종 입력용 reference governor는 별도 구현 대상이다. 고도 목표 변화에는 새 추력 전환을 시작하지 않고 고도 루프로 응답한다.

## 파일과 실행

- `controller/thrust_altitude_controller.hpp`: 표준 C++17만 사용하는 제어기.
- `verification/test_thrust_altitude.cpp`: 입력 검증 및 합성 폐루프 시나리오.
- `verification/run_thrust_altitude_tests.sh`: WSL에서 빌드·검증.
- `verification/thrust_altitude_results/`: CSV, 실행 결과, 비교 그림.
- `verification/plot_thrust_altitude.py`: CSV로 그림 생성.
- `REVIEW_PX4_HIGH_SPEED.md`: 앞서 수행한 기존 PX4 속도 경로 검토. 현재 초안은 이후 사용자가 선택한 자세·추력 구조를 반영한다.

PowerShell:

```powershell
wsl.exe -d Ubuntu-22.04 -- bash /home/ghm8260/Px4_velocity/verification/run_thrust_altitude_tests.sh
python "\\wsl.localhost\Ubuntu-22.04\home\ghm8260\Px4_velocity\verification\plot_thrust_altitude.py"
```

## 검증 범위

시험은 100 Hz의 단순 수직 운동 모델이다. 실제 자세는 quaternion 1차 지연, 실제 추력은 1차 지연으로 생성한다. PX4 자세/각속도 제어기, 6DoF, 수평 항력, 모터별 할당, 진동, 센서 잡음, 실제 전진 비행은 포함하지 않는다. 수평 속도를 시뮬레이션하지 않으므로 300~400 km/h 달성에 관한 결과가 아니다.

예시 입력: 호버 추력 0.5, 목표 추력 0.8, 목표 고도 일정. 전환 시간 설정 10초, 안정 확인 1초.

| 시나리오 | 관찰 결과 |
|---|---|
| 자세 지연 0.25초 / 모터 지연 0.08초 | 약 11초에 Holding, 최대 고도 오차 약 0.051 m |
| 자세 지연 1초 | 약 13.2초에 Holding, 최대 고도 오차 약 0.049 m |
| 자세가 전혀 움직이지 않음 | 고정 추력 단계 진입하지 않음, 추력 0.5 유지, 전환 제한시간 후 Fault |
| Holding 중 목표 고도 +1 m | 추력 0.8을 유지하면서 피치로 고도 추종 |
| 목표 추력 0.8 → 0.65 | 자세·추력 전환을 다시 수행 |
| 실제 호버 추력 0.52 / 제어기 모델 0.5 | 피드백 보정 시험, 최대 고도 오차 약 0.242 m |
| 목표 추력에 비해 작은 기울기 한계 | Holding 진입 금지, 전환 실패 표시 |

잘못된 추력축·부호, 범위 초과, NaN, 잘못된 quaternion, 오래되거나 미래인 상태, 역행/정지/과도한 시간 간격, invalid estimate, 진입 기울기와 설정 오류를 검사한다. 정상 상태·전환 중 quaternion 정규화, 자세 변화율, 추력 변화율 및 범위를 검증한다.

이 결과의 작은 고도 오차는 예시 모델에 대한 수치다. 실기 성능으로 인용하거나 튜닝값으로 복사하면 안 된다.

## 인터페이스 참고

[PX4 공식 Offboard 문서](https://docs.px4.io/main/en/flight_modes/offboard): `VehicleAttitudeSetpoint`의 `q_d`와 `thrust_body`, body FRD/NED 좌표계, 제어 계층 선택 정의를 확인했다. 실제 연결 시 선택한 PX4/px4_msgs 버전의 타입, timestamp 동기화, OffboardControlMode와 메시지 신선도 처리를 별도로 통합 검증해야 한다.
