# Raspberry Pi S2 제어기 소스 패키지

이 폴더 하나를 Raspberry Pi에 복사해 ROS 2 패키지를 빌드할 수 있다. 대상 환경은 Ubuntu 22.04 ARM64와 ROS 2 Humble이다. PC용 실행 파일, Gazebo, 가상 조종기, 원시 로그는 포함하지 않는다. ROS 2 및 통신 Agent는 별도 의존성이다.

**실기 비행 적합성은 미확인 상태다.** 동봉한 YAML은 시뮬레이션 기준값이다. 실제 기체의 설정 파일은 별도로 관리한다. S2의 시뮬레이션에서 프로펠러 회전수 경고 기준 초과와 고속 수동 Hold 전환 시 급격한 자세 변화가 관측됐다. 계획 감속 시험과 수동 전환 시험은 서로 다른 시험이다.

- [설치 및 오프라인 검증](INSTALL_KO.md)
- [재부팅 후 확인 순서](RUN_AFTER_REBOOT_KO.md)
- [소스 커밋과 파일 해시](VERSION.json)

| 구성 | 역할 |
|---|---|
| `controller/` | S2 헤더 7개. AMAX 추력표와 추력·공기력 보정 포함 |
| `ros2/velocity_offboard/` | ROS 2 C++ 노드와 독립 빌드 설정 |
| `config/controller.yaml` | 시뮬레이션 기준 설정. 사용자 설정은 별도 경로에 보관 |
| `interfaces/px4_msgs/` | 기준 PX4 펌웨어의 메시지 정의 12개 |
| `interfaces/dds_topics.reference.yaml` | 비교용 DDS 목록. 실기 펌웨어에 자동 적용하지 않음 |
| `scripts/` | 무결성·설정·메시지 검사, 빌드, 환경 및 명시적 실행 |
| `tests/` | 기체 연결 없이 수행하는 C++ 회귀 검사 |

## 개발 PC에서 갱신

원본 저장소 루트에서 작업한다. 아래 명령은 개발 PC용이다. 배포 폴더만 복사한 Pi에는 내보내기 스크립트가 필요 없다.

```bash
python3 delivery/export_raspberry_pi_s2.py --check
```

제어기 소스를 수정한 경우 먼저 해당 변경을 커밋하고 아래 명령으로 동기화한다. 스크립트는 Git에 저장된 제어기 헤더와 노드, 구성 검사기, 시험 코드를 가져온다. CMake의 설정 파일 경로를 배포 구조에 맞춘다. 설치 설명서와 PX4 인터페이스는 패키지 안에서 별도 관리한다.

```bash
python3 delivery/export_raspberry_pi_s2.py
bash delivery/raspberry_pi_s2/tests/check_s2.sh verification/aero_support25/controller
python3 delivery/export_raspberry_pi_s2.py --archive
```

기준 YAML이 달라지면 자동 갱신을 중단한다. 두 파일의 차이를 검토한 후 배포 기준 파일만 갱신한다. 기체별 설정은 `config/*.local.yaml` 또는 패키지 외부에 보관한다. 이 파일은 내보내기 대상과 압축 목록에 포함되지 않는다. 새 아카이브는 `delivery/staging/`에 만들어진다. 출력된 SHA-256과 수신 측 해시를 비교한다.

`VERSION.json`의 `source_commit`은 마지막으로 원본 제어기 입력이 변경된 커밋이다. 패키지를 추가한 커밋과 다를 수 있다. 파일 해시는 우발적인 변경을 확인하기 위한 값이다.
