# Raspberry Pi 설치와 오프라인 확인

아래 예시는 패키지를 `~/raspberry_pi_s2`에 새로 배치한 경우다. 기존 실기 패키지와 기체별 YAML은 별도로 보관한다. 다른 ROS 워크스페이스가 로드되지 않은 Bash 터미널을 사용한다.

## 1. 환경 확인

이 패키지는 Ubuntu 22.04 ARM64, ROS 2 Humble, C++17과 Python 3 기준이다. ROS 2 Humble이 이미 설치된 환경을 가정한다. 설치된 운영체제나 커널을 자동으로 변경하지 않는다.

```bash
cd ~/raspberry_pi_s2
uname -m
test -f /opt/ros/humble/setup.bash
python3 -B scripts/verify_package.py
```

Pi의 64비트 Linux에서는 `aarch64`를 확인한다. 필요한 빌드 도구는 g++, CMake, colcon, Python PyYAML이다. ROS 2 구성에는 ament_cmake, rclcpp, std_msgs, std_srvs, rosidl_default_generators, rosidl_default_runtime과 rmw_fastrtps_cpp가 필요하다. 기존 호스트에서 빌드한 `build/`, `install/`은 복사하지 않는다.

## 2. 메시지와 설정 검사

```bash
python3 -B scripts/check_config.py
python3 -B scripts/check_interfaces.py
bash tests/check_s2.sh
```

첫 명령은 기준 YAML의 키와 범위를 확인한다. 두 번째 명령은 패키지 내부의 메시지 정의와 DDS 목록을 확인한다. 마지막 명령은 별도의 C++ 실행 파일로 3가지 자세 응답 지연에서 총 3,300주기를 검사한다. 이 단계에서는 제어기 노드와 통신을 시작하지 않는다.

실제 비행제어기에 사용한 PX4 소스가 있는 환경에서는 해당 소스의 정의와 DDS 설정도 비교한다. 아래 경로는 실제 소스 경로로 바꾼다. 사용자 지정 DDS 파일로 펌웨어를 빌드했다면 `--dds`로 그 파일을 지정한다.

```bash
python3 -B scripts/check_interfaces.py /path/to/actual/PX4-Autopilot
```

검사가 실패하면 메시지 버전과 토픽 구성이 일치하는지 검토한다. 파일 비교만으로 FC에 실제로 설치된 이미지 또는 통신 상태를 확인할 수는 없다.

## 3. 소스 빌드

```bash
bash scripts/build_controller.sh
source scripts/env.sh
ros2 pkg prefix velocity_offboard
ros2 pkg executables velocity_offboard
```

현재 폴더 아래 `install/velocity_offboard`와 `velocity_offboard controller`를 확인한다. 빌드 스크립트는 동봉한 px4_msgs를 사용한다. Pi에서 메모리가 부족하면 `CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build_controller.sh`로 재시도할 수 있다. 다른 경로의 CMake 캐시가 남은 경우 새 폴더에 패키지를 풀고 다시 빌드한다.

## 4. 통신과 기체 설정 분리

기존 환경에서 사용하던 Micro XRCE-DDS Agent가 실기 FC와 호환된다면 그대로 유지한다. 별도 설치가 필요할 경우 `bash scripts/build_agent.sh`는 네트워크에서 지정 리비전의 소스를 가져와 `deps/agent/` 아래에 빌드한다. Git, CMake 및 네트워크 연결이 필요하다. Agent 빌드와 실제 장치 통신은 이 패키지의 오프라인 검증 범위에 포함되지 않는다.

실제 보드, 펌웨어, 연결 포트, 네임스페이스와 DDS 도메인을 대조한다. 동봉된 스크립트가 FC 파라미터, 장치 경로 또는 펌웨어를 변경하지 않는다. `scripts/env.sh`는 기본 도메인 86과 로컬 ROS 통신을 사용하며 기존 `ROS_DOMAIN_ID` 값을 우선한다. 기존 환경의 DDS 설정을 기록해 두고 병행 실행을 피한다.

`config/controller.yaml`은 시뮬레이션 입력이며 기본 실행 인자로 허용하지 않는다. 별도로 검토한 기체 설정 경로를 사용한다. 설정 검사 성공은 실제 질량, 추력, 회전수 또는 제어주기 검증을 대신할 수 없다.
