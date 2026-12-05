# Git 기준 버전과 복원

저장소: git@github.com:ghm8260/Drone-Speed-Controller_Angle-throttle.git
작업 위치: /home/ghm8260/Px4_velocity

## 분기

- main: 현재 SITL 검증 기준. 협조 제어/DOB 신규 구현을 섞지 않는다.
- baseline/sitl-cap80-aero25-20261205: 기준 브랜치.
- sitl-baseline-2026-12-05: 기준 커밋 태그.
- feature/coordinated-transition-dob: 다음 개선용 브랜치.

기준 결과: 최고289.28km/h, 감속1501m, Hold1848m, 최대거리1847.71m.
가속 최대하강0.863m, 감속 최대상승0.331m.
정상 Hold 성공. Hold 이후4.4cm 후퇴와5.65초 관측 한계는 미해결 항목이다.
이 태그는 SITL 기준이며 실기 검증 완료 버전이 아니다.

## 보존 범위

소스, 중앙 YAML, 실행 스크립트, Simulink, 검증 코드, 원본/overlay 플러그인,
대표 실측 요약과 그래프를 추적한다.
baseline의 tracking-model.tar.gz에는 원본 T022 모델/메시/월드/플러그인이 들어 있다.
T022-Body.stl은121MB로 GitHub 단일파일 제한을 넘으므로 바이트를 바꾸지 않고 압축했다.
measured-flight.tar.gz에는 대표 시험20261205T104608410776Z의 ULog와 동역학 CSV가 들어 있다.
다른 대용량 시험/빌드 폴더는 삭제하지 않고 로컬에 유지하며 Git에서 제외한다.

## 무결성 확인 / 압축 자료 복원

~~~bash
cd ~/Px4_velocity
python3 verification/verify_git_baseline.py
python3 verification/verify_git_baseline.py --extract
~~~

두 번째 명령은 프로젝트의 .baseline_restore/ 안에만 복원한다.
기존 tracking 프로젝트와 시험 폴더를 덮어쓰지 않는다.
동일 경로에 다른 내용이 있으면 중단한다.
model/ 아래 tracking용 simulation/, flight/ 아래 대표 log/와 dynamics/가 생성된다.

## 의존성과 재현 한계

Ubuntu22.04 / ROS2 Humble / Gazebo Harmonic(libgz-sim8 8.14.0).
PX4/Agent 정확한 커밋과 기존 실행 파일 해시는
baselines/sitl-2026-12-05/dependencies/versions.json에 있다.
PX4는 깨끗한 upstream 상태가 아니므로 그 커밋만 checkout하면 완전히 같은 소스가 아니다.
실행 관련3개 파일의 변경은 px4-runtime.patch, Gazebo 하위모듈 월드 변경은 gz-world.patch에 보존했다.
메시지 정의와 생성 airframe도 함께 보존했다.
에이전트 및 PX4 컴파일된 실행 파일은 Git에 넣지 않으므로 새 PC에서는 의존성을 설치·재빌드해야 한다.
같은 머신에서는 기존 ~/PX4-Autopilot, ~/tracking/project,
~/tracking_rate/dependencies/build-agent/MicroXRCEAgent를 사용한다.
일부 검증 코드에는 이 기존 경로가 명시되어 있으므로 다른 사용자/경로로 이동할 때 정합성을 점검해야 한다.
깨끗한 새 머신에서의 전체 설치·재현 시험은 이번 백업 범위에서 수행하지 않았다.

## 브랜치 전환 시

비행/시뮬레이션이 종료된 상태에서 전환한다.
~~~bash
cd ~/Px4_velocity
git status
git switch main
source sitl/env.sh
bash sitl/build.sh
bash verification/aero_support25/build.sh
python3 sitl/prepare.py prepare
~~~

브랜치를 바꿔도 기존 install/ 실행 파일이나 sitl/runs/의 동결 스냅샷이 자동 변경되지 않는다.
반드시 재빌드와 새 prepare 뒤 재부팅 실행 안내를 따른다.
개선 개발로 돌아갈 때는 git switch feature/coordinated-transition-dob.
