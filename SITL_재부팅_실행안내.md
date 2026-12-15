v261216에서는 S2와 함께 시험한 AMAX 추진 모델로 새 실행 폴더를 준비합니다. 기존 기본 기체는 --plant baseline으로 선택합니다.

시뮬레이터 설정: config/simulation.yaml의 scheduler_redistribution_enabled=false가 기본입니다.
추가 포화 재배분만 OFF; CT(J), 모터 응답, 공기력25%, 총추력 상한85%는 유지합니다.
새 체크아웃에서 최초 1회: python3 verification/scheduler_px4_only/build.py

현재 조종기 스위치 운용 절차는 [RC_SWITCH_GUIDE.txt](RC_SWITCH_GUIDE.txt)를 따른다.

기존 enable true 명령은 기본 RC 모드에서 사용하지 않는다.

재부팅 후 수동 시뮬레이션 — 모든 명령은 WSL Ubuntu22.04에서 실행
최초 설치/빌드를 마쳤다는 전제. 예시 압축 해제 위치 ~/Px4_velocity.

터미널1: 새 실행 스냅샷 준비 + Agent
  cd ~/Px4_velocity
  source sitl/env.sh
  python3 sitl/prepare.py prepare --plant amax2826
  bash sitl/run.sh agent
이 단계에서 이전 PX4/Gazebo가 실행 중이면 준비를 중단한다.

터미널2: Gazebo
  cd ~/Px4_velocity
  bash sitl/run.sh gazebo
T022 모델이 표시되는지 확인.

터미널3: PX4 SITL
  cd ~/Px4_velocity
  bash sitl/run.sh px4
PX4 콘솔이 나온 뒤 다음 터미널 진행.

터미널4: 가상 조종기 (지속 실행)
  cd ~/Px4_velocity
  bash sitl/run.sh rc
처음에는 채널8 OFF. 이 터미널에서 o + Enter=ON, h + Enter=OFF/Hold.
이는 PC 키 입력을 가상 RC PWM으로 변환해 실제 PX4 RC 경로를 거치는 시험 도구다.
실기에서는 물리 조종기/수신기가 이를 대신하므로 이 도구를 실행하지 않는다.

터미널5: 제어기
  cd ~/Px4_velocity
  bash sitl/run.sh controller
시작 상태는 stage=0. 시동/이륙은 하지 않는다.

Windows QGC:
PX4 SITL의 MAVLink UDP 링크(기본 GCS 수신14550)에 연결한다.
WSL mirrored/NAT 네트워크에 따라 Windows 방화벽 및 호스트 전달 설정이 다르다.
연결 안 되면 PX4 콘솔 mavlink status와 Windows QGC UDP 설정을 확인한다.
수동 이륙 후 원하는 고도에서 Hold. 가상 RC 스틱은 중립이며 초기 비행 모드 슬롯은 Hold.

터미널6: 상태
  cd ~/Px4_velocity
  bash sitl/run.sh status
feedback=1, rc_valid=1, rc_switch=0, rc_ready=1을 확인.
터미널4에서 o + Enter → nav=14/stage=3/command_active=1, 기준 고도 캡처 확인.
1700m에서 stage=4 감속 → stage=5 Hold 요청 → nav=4/stage=0.
ON을 유지하면 재시작하지 않는다.
재시험: 터미널4 h + Enter → 안정된 Hold/rc_ready=1 → o + Enter.
중간 해제: h + Enter는 즉시 PX4 Hold 선택이며 커스텀 정상 감속 완료를 기다리지 않는다.
QGC에서 다른 모드를 선택하면 외부 제어기가 그 모드를 다시 Offboard로 바꾸지 않는다.

종료:
Hold/착륙을 확인하고 제어기 종료(Ctrl+C), PX4 콘솔 shutdown, Gazebo 종료, RC/Agent 종료.
RC 도구를 비행 중 먼저 종료하면 RC 상실 보호가 동작한다.

설정:
config/controller.yaml 변경 → 노드 중지 → 시뮬레이터 중지 → 새 prepare 순서.
시험 스냅샷의 설정을 실행 도중 수정하지 않는다. 설정은 노드 시작 시 읽는다.
