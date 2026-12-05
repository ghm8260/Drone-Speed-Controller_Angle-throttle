# PX4 멀티콥터 300~400 km/h 속도·고도 제어 검토

검토일: 2026-12-04 (Asia/Seoul). 범위: 소스 읽기 및 독립 오프라인 제어기 호출 검증. 펌웨어·기존 모델 수정, FC 연결, 파라미터 업로드, SITL 비행 및 실비행은 수행하지 않았다.

## 결론

- 사용자 확인: 100 m/s 미션 명령에 실속도 약 35 m/s를 기록한 시험과 Acro 최고속도 330 km/h 시험은 **모두 ArduPilot**이다. Acro에서는 사람이 고도를 조절했다. 이 기록은 PX4의 속도 제한이나 자동 고도 유지 성능을 입증하지 않는다.
- PX4도 Offboard 속도 입력과 미션 입력이 공통 위치·속도 제어기를 사용한다. **Offboard로 바꾸고 큰 속도 값만 보내는 방식은 공통 제한을 해결하지 못한다.**
- 반면, Offboard는 미션의 경유점·경로 평활화 계층을 대신할 수 있다. 공통 제한과 기체 모델을 맞춘 상태에서 속도·고도 폐루프의 기준 성능을 확인하는 데 의미가 있다.
- 현재 소스에서 속도 제어기 자체의 고정된 35 m/s 한계는 확인되지 않았다. 실제 제어기에 100 m/s 입력과 120 m/s 제한을 주면 내부 목표가 100 m/s로 유지되는 것을 검증했다. 이는 **소프트웨어 목표값 처리** 결과이며 비행 성능 검증은 아니다.
- 현재 자료만으로 PX4 속도 제어기를 반드시 교체해야 한다고 단정할 수 없다. 먼저 제한·포화·자세 추종·고도 추정을 분리해서 검증하고, 필요하면 고속용 외부 속도·고도 제어기가 자세·추력을 출력하는 구조로 발전시키는 것이 합리적이다.

## 확인한 현재 프로젝트

최초 분석은 Windows 작업 폴더에서 시작했으며, 현재 작업 위치는 /home/ghm8260/Px4_velocity다. 관련 기존 프로젝트는 다음이다.

| 대상 | 확인 내용 |
|---|---|
| `C:\Users\ninano-131\Documents\PX4\multicopter` | PX4 제어 캐스케이드의 Simulink 구현, 예시 Plant, 실제 C++ 소스 비교 하네스 |
| `/home/ghm8260/PX4-Autopilot` (WSL Ubuntu-22.04) | HEAD `f051a9d4e75fb0abf2babc309a977c814f44fb37`, describe `v1.18.0-beta1-217-gf051a9d4e7-dirty` |
| 기존 로컬 변경 | EKF `estimator_interface.cpp`, Gazebo bridge 및 서버 설정, simulation 하위 모듈, 관리 파일 변경 등. 이번 검토에서 수정하지 않음 |
| 검토한 제어 소스 | `mc_pos_control`, `mc_att_control`, `mc_rate_control`, `flight_mode_manager`, `mavlink`의 tracked diff는 없음 |
| 실기 자료 | 확인한 Windows 프로젝트에는 두 ArduPilot 비행의 실제 DataFlash 로그·설정·미션이 없음. ArduPilot 버전도 미확인 |

로컬 체크아웃은 실제 FC에 설치된 펌웨어라는 뜻이 아니다. 현재 검토의 PX4 동작 설명은 위 커밋에 한정한다.

기존 README와 비교 보고서에는 저속 위치 스텝·포화 시나리오의 소스 대조 결과가 있다. 보고서 앞부분은 수정 전 문제이며, 뒤의 '수정 후 재검증' 절과 구분해야 한다. 이번 검토에서는 그 전체 Simulink 비교를 다시 실행하지 않았다.

## Offboard 속도 제어로 가능한 부분

### 명령 경로

미션은 대략 다음 경로를 사용한다.

`Navigator → FlightTaskAuto/PositionSmoothing → trajectory_setpoint → mc_pos_control → 자세 → 각속도 → 할당기`

MAVLink Offboard 속도 명령은 다음 경로로 들어간다.

`SET_POSITION_TARGET_LOCAL_NED → MavlinkReceiver → trajectory_setpoint → mc_pos_control → 자세 → 각속도 → 할당기`

- MAVLink 수신기는 local-NED 속도 필드를 setpoint로 전달한다. 이 경로는 미션 경유점 평활화와 순항 속도 선택을 통과하지 않는다.
- `FlightTaskAuto.cpp:400–413`은 미션 순항 속도를 `MPC_XY_VEL_MAX`로 제한한다. `:763–770`은 순항 속도·최대 속도·가속도·jerk를 경로 평활화기에 전달한다.
- Offboard를 사용하면 외부에서 가속·감속과 jerk를 고려한 목표를 만들 수 있다. 원시 속도 명령을 쓴다고 미션의 평활화가 자동으로 붙는 것은 아니다.
- 수평 속도와 고도 위치 목표를 조합하는 입력은 PositionControl 코어에서 유효하다. 단순히 `vz=0`만 보내는 것은 수직속도 제어이며, 누적 고도 오차를 되돌리는 고도 위치 루프와 같지 않다. 실제 메시지 조합·좌표계·제어 플래그는 사용할 MAVLink/ROS 2 경로에서 통합 검증해야 한다.

### Offboard에도 남는 제한

| 제한 | 로컬 소스 근거 | 의미 |
|---|---|---|
| 공통 수평 속도 | `MulticopterPositionControl.cpp:539–548` | `MPC_XY_VEL_MAX`와 유한한 추정기 `vxy_max` 중 작은 값을 사용 |
| 속도 벡터 norm 포화 | `PositionControl.cpp:127–140` | 위치 목표 없이 속도만 넣어도 `_positionControl()`을 실행해 XY 벡터 크기를 제한 |
| 기울기 | `MulticopterPositionControl.cpp:525–528`, `PositionControl.cpp:217–223` | 비행 중 기울기 한계 적용 후 수직 추력을 기울기에 맞춰 환산 |
| 전체 추력과 수평 여유 | `PositionControl.cpp:163–185` | 수평 추력 여유를 확보하면서 수직 제어를 우선하고, 남은 추력으로 XY를 제한 |
| 속도 적분 anti-windup | `PositionControl.cpp:157–204` | 포화 시 적분 누적을 억제함. 속도 오차가 크다고 추력이 무제한 커지지 않음 |
| 설정 자동 재계산 | `MulticopterPositionControl.cpp:124–160` | `SYS_VEHICLE_RESP`가 기울기·가속·jerk를, `MPC_XY_VEL_ALL`이 여러 속도 설정을 덮어쓸 수 있음 |

소스의 파라미터 메타데이터는 `MPC_XY_VEL_MAX` 기본 12 m/s, max 20 m/s이다. **메타데이터의 max와 실행 코드의 상수 클램프는 구분해야 한다.** 확인한 PositionControl 코어는 20이라는 상수로 제한하지 않고 전달받은 한계를 사용한다. 이번 probe는 파라미터 저장·전송 계층을 건너뛰므로 QGC에서 100 이상을 저장할 수 있다는 검증이 아니다. 높은 목표를 정식 지원하려면 메타데이터, 파라미터 적용·readback, 상위 로직을 함께 검토해야 한다.

`MPC_TILTMAX_AIR`는 기본 45°, 메타데이터 상한 89°이며 실제 코드도 `MAX_SAFE_TILT_DEG=89`로 제한한다. 89°는 수치 계산 경계이며 고도 유지 가능한 기울기나 권장 운용값이라는 뜻이 아니다.

## PX4 제어기 수정이 필요한 부분과 조건

| 항목 | 판단 |
|---|---|
| 외부 속도·고도 목표 수신 | 기존 인터페이스 활용 가능. 새 속도 수신기를 만들 필요는 현재 확인되지 않음 |
| 목표 속도 범위·메타데이터·설정 연동 | 83~111 m/s 목표를 일관되게 지원하려면 정비 대상. 제어 법칙 교체와는 별개 |
| 가속·감속·선회 궤적 | 외부 Offboard 목표 생성기로 구현 가능. 미션 유지가 필요하면 Auto 경로 생성기의 제한·제동·코너 동작도 검토 |
| 속도 PID 및 고도 루프 | 포화가 아닌 구간에서 충분히 추종하는지 먼저 확인. 로그 없이 전면 교체 필요성을 단정할 수 없음 |
| 고속 항력·추진 성능 보상 | 기체별 식별 자료로 필요성을 판단. 외부 가속도 feedforward나 전용 속도·고도 제어기로 구현 가능 |
| 속도·고도·추력의 공동 제한 | 고도 오차와 제어 여유를 고려해 속도 목표를 낮추는 로직이 필요. 기존 수직 우선 추력 포화만으로 기체 전체의 여유가 보장되지는 않음 |
| 자세·각속도·할당기 | 우선 PX4 구조를 유지하고 해당 기체용으로 검증·튜닝. ArduPilot Acro 성공이 PX4 게인·필터·할당기의 검증을 대신하지 않음 |
| 추정기·센서 | 실제 고속 비행에서 고도·속도 추정, 진동, 압력 오차, 지연을 확인. 컨트롤러만 고쳐 해결되는 문제인지 구분 |

확장 구조의 후보는 다음과 같다.

`목표 속도·고도 → 외부 고속 속도/고도 제어기 → 자세 quaternion + 총추력 → PX4 자세·각속도 제어 → 할당기`

이 구조는 Acro 모드가 아니며, PX4 소스를 수정하지 않고도 Offboard attitude 인터페이스로 실험할 수 있다. `commander/ModeUtil/control_mode.cpp:111–140`에서 trajectory / attitude / rates 경로가 구분되는 것을 확인했다. Attitude Offboard에서는 일반 위치·속도 제어기가 고도를 유지해 주지 않으므로 외부가 고도 루프, 추력 포화, 목표 변화, 통신 지연·끊김 대응을 책임져야 한다. '외부 피치 명령 + 기존 PX4 고도 유지'가 그대로 동시에 작동한다고 가정해서는 안 된다.

장기적으로 FC 내부 실행이 필요하면 검증한 제어 로직을 PX4 내부 모듈 또는 위치 제어 확장으로 옮길 수 있다. 외부 제어기 개발과 PX4 펌웨어 수정은 같은 의미가 아니다.

## 실제 PX4 C++ 오프라인 검증

`verification/run_probe.sh`가 기존 `PositionControl.cpp`, `ControlMath.cpp`를 수정 없이 컴파일한다. 기존 프로젝트의 플랫폼 shim과 생성된 uORB 헤더를 사용한다. 입력 상태는 정지, 수직 오차 0, 예시 hover thrust 0.5, 최대 정규화 추력 1이다. 각 경우는 새 제어기에 한 번 update를 호출한다.

| 경우 | 입력 수평 속도 | 전달한 속도 한계 | 출력 내부 속도 목표 | 출력 추력 방향 기울기 | 결과 |
|---|---:|---:|---:|---:|---|
| 속도 한계 12 | 100 | 12 | 12 | 45° | PASS |
| 속도 한계 35 | 100 | 35 | 35 | 45° | PASS |
| 속도 한계 120 | 100 | 120 | 100 | 45° | PASS |
| 대각선 입력 | X=100, Y=100 | norm 100 | X≈70.711, Y≈70.711 | 45° | PASS |
| XY 속도 + Z 위치 | 100 | 120 | 100 | 45° | PASS |
| 기울기 한계 80°, 추력 한계 1 | 100 | 120 | 100 | 약 60° | PASS |

마지막 경우는 수직 추력 0.5를 유지하며 총추력을 1로 제한하기 때문에 최종 기울기가 약 60°가 된다. 이는 **예시 hover 값에 따른 결과**이며 실제 기체에 공통인 60° 상한이 아니다. 35 m/s 경우도 사용자가 보고한 ArduPilot 현상을 재현한 것이 아니라 임의의 한계를 전달한 제한 동작 시험이다.

결과 파일: `verification/position_control_probe.csv`. 6/6 PASS, 실행 종료 코드 0. 이 검증은 MAVLink 수신·전체 스케줄링·EKF·모터·공력·폐루프 비행을 포함하지 않는다. 120 m/s 한계는 시험 입력이지 실기 권장 설정이 아니다.

## 기존 Simulink 모델의 사용 범위

`multicopter_controller_params.m:30–38`의 기본값은 XY 12 m/s, tilt 45°, 최대 정규화 추력 1이다. `multicopter_vehicle_params.m:25–55`의 질량 1.5 kg, hover 0.5, 항력 계수 0.05 및 0.01은 예시다.

해당 모델의 정의를 그대로 사용한 정상 수평비행 계산:

- 최대 총추력: `mg / hover = 29.42 N`.
- 속도 100 m/s에서 모델 항력: `0.05*v + 0.01*v^2 = 105 N`.
- 고도를 유지하면서 이 항력을 이기기 위한 총추력: `sqrt((mg)^2 + 105^2) ≈ 106.03 N`.

따라서 현재 가상 기체는 제한값만 바꿔도 100 m/s 정상 수평비행을 달성할 수 없는 설정이다. 이것은 실제 고속 기체가 불가능하다는 결론이 아니다. 실제 질량·관성·추력 곡선·전진 비행 중 추진 성능·자세별 항력으로 모델을 다시 구성해야 한다.

현재 모델은 제어 블록 동작 비교용으로 활용 가능하다. 입력도 기존 위치·yaw 중심이므로 Offboard 속도·혼합 축 입력 검증에 맞는 별도 테스트 입구가 필요하다. 센서/EKF가 없고 피드백이 이상적이며, 바람·배터리 저하·고속 추진 성능 변화 등을 반영한 실기 모델이 아니다.

## ArduPilot 35 m/s 기록의 해석과 다음 자료

QGC는 지상국이며, 실제 명령 제한과 제어 동작의 주체는 ArduPilot이었다. ArduPilot 공식 Auto 설명도 경로 및 가속 한계에 따라 목표 속도를 낮추는 동작을 명시한다. 다만 그것이 이번 35 m/s의 원인이라는 증거는 아직 없다.

다음 구분이 필요하다.

1. 저장·실행된 미션의 속도 명령이 정말 100 m/s인지 확인한다. UI 입력값과 제어기 적용값을 구분한다.
2. 내부 목표 자체가 35 부근이면 명령 적용·파라미터·경로 제약을 조사한다.
3. 내부 목표는 높지만 기울기 목표가 제한되면 기울기·가속도·고도 유지 관련 제한을 조사한다.
4. 기울기 목표는 충분하지만 실제 자세가 따라가지 못하면 자세·각속도·모터 포화를 조사한다.
5. 실제 자세가 따라가는데 속도가 부족하면 추력·항력·고도 유지에 사용되는 출력과 가속 구간 길이를 조사한다.

필요 자료는 ArduPilot DataFlash `.BIN`/`.log`, 파라미터 내보내기, 실제 미션 파일, FC 펌웨어 버전이다. 앞서 ULog를 요청했으나 펌웨어가 ArduPilot로 확인되었으므로 **ULog가 아닌 ArduPilot 로그**가 맞다. Acro 최고속도 구간의 속도 벡터·고도·수직속도·자세·스로틀·배터리·바람 조건도 확인해야 한다. 사람이 조절했다는 사실만으로 고도가 떨어졌거나 유지됐다고 단정하지 않는다.

고속 비행 판단 기준은 최고속도 한 점 외에 유지 시간, 고도 오차, 최대 수직속도, 자세 추종 오차, 모터 포화 및 잔여 제어 여유로 정해야 한다. 고도 기준과 허용 오차는 아직 사용자와 확정하지 않았다.

## 출처 및 재현

- [기존 프로젝트 README](../PX4/multicopter/README.md)
- [현재 모델 제어 파라미터](../PX4/multicopter/multicopter_controller_params.m)
- [현재 모델 기체 파라미터](../PX4/multicopter/multicopter_vehicle_params.m)
- [PX4 고정 커밋 PositionControl](https://github.com/PX4/PX4-Autopilot/blob/f051a9d4e75fb0abf2babc309a977c814f44fb37/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L127)
- [PX4 고정 커밋 상위 제어 모듈](https://github.com/PX4/PX4-Autopilot/blob/f051a9d4e75fb0abf2babc309a977c814f44fb37/src/modules/mc_pos_control/MulticopterPositionControl.cpp#L525)
- [ArduPilot Auto 공식 문서](https://ardupilot.org/copter/docs/auto-mode.html)
- [ArduPilot 파라미터 문서](https://ardupilot.org/copter/docs/parameters.html) — 현재 페이지는 개발 버전이며 실기 버전의 이름·범위와 동일하다고 가정하지 않음.

WSL에서 오프라인 재현:

```bash
bash /home/ghm8260/Px4_velocity/verification/run_probe.sh
```

이 명령은 본 프로젝트 verification 폴더의 실행 파일·CSV·커밋 기록만 갱신한다. PX4 소스 및 기존 Simulink 프로젝트를 변경하지 않는다.
