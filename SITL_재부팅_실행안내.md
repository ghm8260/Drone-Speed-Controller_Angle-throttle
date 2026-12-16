# 재부팅 후 S2 시뮬레이션 실행

## 현재 PC에서 v261216 기준 조건으로 실행

WSL Ubuntu-22.04에 남아 있는 13조건 비교 시험의 S2 기준 조건(REF)과 AMAX 2826 / APC 9×6E 모델을 사용한다. 한 번에 한 대의 SITL만 실행한다. Gazebo 화면을 보려면 WSLg가 필요하다. 실기와 연결하지 않고 QGroundControl(QGC)에 표시된 기체가 시뮬레이터인지 확인한다.

### 1. 터미널 열기

Windows Terminal에서 Ubuntu-22.04 탭을 6개 연다. PowerShell 탭을 쓴다면 각 탭에서 다음 명령으로 WSL에 들어간다.

```powershell
wsl.exe -d Ubuntu-22.04 --cd /home/ghm8260/Px4_velocity
```

아래 명령은 모두 WSL에서 실행한다. 각 탭의 작업 경로와 무관하게 실행할 수 있다. 환경 설정은 스크립트가 불러온다.

### 2. 첫 번째 탭에서 새 실행 폴더를 만들고 Agent 켜기

```bash
bash ~/Px4_velocity/sitl/s2.sh prepare && bash ~/Px4_velocity/sitl/s2.sh agent
```

`prepare`가 성공하면 `sitl/runs/manual_s2_*`에 새 폴더를 만들고 `sitl/latest_run.txt`를 갱신한다. Agent는 UDP 8888을 사용한다. 준비에 실패하면 다음 단계로 넘어가지 않는다. 폴더를 선택하거나 프로그램을 띄우지 않고 입력만 검사하려면 `bash ~/Px4_velocity/sitl/s2.sh check`를 쓴다.

### 3. 두 번째 탭부터 한 줄씩 실행

앞 탭의 프로그램을 계속 실행한 채 다음 탭으로 이동한다.

| 탭 | WSL 명령 | 확인 사항 |
|---|---|---|
| 2 | `bash ~/Px4_velocity/sitl/s2.sh gazebo` | Gazebo에 T022가 보이고 시뮬레이션 시간이 흐른다. |
| 3 | `bash ~/Px4_velocity/sitl/s2.sh px4` | PX4 초기화가 끝나고 `pxh>` 콘솔이 나온다. |
| 4 | `bash ~/Px4_velocity/sitl/s2.sh rc` | 가상 RC 채널 8을 OFF로 유지한다. |
| 5 | `bash ~/Px4_velocity/sitl/s2.sh controller` | 제어기가 대기한다. 자동으로 시동하거나 이륙하지 않는다. |
| 6 | `bash ~/Px4_velocity/sitl/s2.sh status` | 상태를 한 번 출력한다. 확인할 때마다 다시 실행한다. |

### 4. Windows QGC에서 수동 이륙 후 S2 시작

1. QGC에서 PX4 SITL 연결을 확인한다. 기본 GCS 수신 포트는 UDP 14550이다. 연결이 안 되면 3번 탭의 PX4 콘솔에서 `mavlink status`로 GCS 링크를 확인한다.
2. QGC에서 시뮬레이션 기체를 이륙시키고 원하는 고도에서 Hold로 정지한다. 직전 자동 비교 시험은 50 m에서 시작했다. 수동 실행의 기본 이륙 고도 설정은 20 m이므로 같은 고도를 원하면 QGC에서 50 m를 선택한다.
3. 6번 탭에서 상태를 다시 확인한다. `nav=4`, `feedback=1`, `rc_valid=1`, `rc_switch=0`, `rc_ready=1`을 기다린다. 지상에서는 `rc_ready=0`이 정상이다.
4. 4번 탭에서 소문자 `o`와 Enter를 누른다. 6번 탭에서 `nav=14`, `stage=3`, `command_active=1`을 확인한다. 진입 시점의 고도가 기준이 된다.
5. 계획 감속 시작 거리는 1,700 m다. 상태에 따라 더 일찍 감속할 수 있다. 정상 종료 시 `stage=4` 감속, `stage=5` Hold 요청을 거쳐 `nav=4`, `stage=0`으로 돌아온다.

4번 탭에서 `h`와 Enter를 누르면 즉시 Hold를 선택한다. 정상 감속 시험을 끝까지 관찰하려면 자동 Hold까지 기다린다. 같은 세션에서 반복할 때는 `h`로 OFF로 되돌리고 안정된 Hold와 `rc_ready=1`을 확인한 뒤 `o`를 입력한다.

### 5. 종료와 재시작

QGC에서 착륙과 시동 해제를 확인한다. 5번 탭에서 Ctrl+C, 3번 PX4 콘솔에서 `shutdown`, 2번 Gazebo 종료, 4번 탭에서 `q`와 Enter, 1번 탭에서 Ctrl+C 순으로 끝낸다. 비행 중 4번 탭을 닫으면 RC 신호가 끊긴다. Gazebo를 다시 열 때는 첫 번째 탭의 `prepare`부터 새로 진행한다.

실행 폴더 경로는 WSL에서 `cat ~/Px4_velocity/sitl/latest_run.txt`로 확인한다. 해당 폴더의 `gazebo.log`, `px4_console.log`, `controller.log`에서 시작 오류를 확인할 수 있다.

### 이 PC의 실행 파일과 범위

- `sitl/s2.sh`는 `sitl/generated/compare15s2`의 PX4와 Agent, `sitl/runs/paired16_S2_REF_wkk9ndpk`의 제어기 및 모델을 사용한다. QGC와 가상 RC에는 `sitl/runs/20261206T040055395548Z`의 수동 초기화 파일 두 개를 사용한다. 원본 폴더와 기존 시험 기록은 수정하지 않는다.
- 위 세 경로는 로컬 빌드와 시험 자료다. 새로 복제한 저장소만으로는 이 절차가 동작하지 않는다. 소스나 YAML이 비교 시험과 달라지면 기존 제어기로 잘못 실행하지 않도록 준비를 중단한다.
- `check`는 파일 해시, 설정, 공유 라이브러리 및 임시 실행 폴더 구성을 검사한다. Gazebo 화면, DDS 통신, QGC 연결은 프로그램을 시작한 뒤 별도로 확인한다.

---

## 별도 외부 PX4와 tracking 의존성을 갖춘 기존 환경용 절차

아래 절차는 기존 외부 빌드 환경에서만 사용한다. 위의 로컬 S2 실행 절차와 혼용하지 않는다.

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
