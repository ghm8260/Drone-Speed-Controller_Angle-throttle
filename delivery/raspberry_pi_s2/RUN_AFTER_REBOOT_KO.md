# 재부팅 후 확인 순서

이 문서는 설치와 빌드가 끝난 환경을 위한 것이다. 자동 시작 서비스는 등록하지 않는다. 재부팅 후에는 먼저 통신을 시작하지 않고 다음 항목을 확인한다.

```bash
cd ~/raspberry_pi_s2
python3 -B scripts/verify_package.py
source scripts/env.sh
ros2 pkg prefix velocity_offboard
ros2 pkg executables velocity_offboard
```

새 터미널에서는 `source scripts/env.sh`를 다시 실행한다. 다른 패키지의 동일 이름 노드나 다른 Agent가 실행 중인지 확인한다. 기존에 검증한 Agent 연결을 사용한다. 장치 경로와 통신 설정은 이 패키지가 선택하지 않는다.

## 별도 설정을 사용한 벤치 확인

프로펠러를 분리한 지상 환경에서 기체 설정, 실제 FC의 DDS 호환성 및 조종기 상태를 확인한다. 아래 `PROFILE`은 별도 검토한 파일의 경로 예시다. 패키지에 해당 기체 설정은 들어 있지 않다.

```bash
PROFILE="$HOME/.config/raspberry_pi_s2/controller.yaml"
python3 -B scripts/check_config.py --config "$PROFILE"
```

노드를 실제로 시작할 때만 별도 명령을 사용한다. 실행 스크립트는 패키지 내부에 빌드된 바이너리와 명시한 설정 파일을 사용한다. 노드에는 자동 시동 및 자동 이륙 기능이 없지만, 제어권 진입 조건이 갖춰지면 실제 명령을 보낼 수 있다.

```bash
bash scripts/run_controller.sh "$PROFILE"
```

다른 터미널에서 현재 상태를 조회할 수 있다.

```bash
cd ~/raspberry_pi_s2
source scripts/env.sh
ros2 topic echo /velocity_offboard/status std_msgs/msg/String --once
```

지상에서 `rc_ready=0`은 정상일 수 있다. 수신 데이터의 갱신 여부와 시각, RC 유효성 및 제어 출력 비활성 상태를 확인한다. 지상 시험을 끝낼 때는 시동 해제 상태에서 실행 터미널의 Ctrl+C로 종료한다. 통신 단절과 고속 제어권 전환은 별도 검증 항목이다.
