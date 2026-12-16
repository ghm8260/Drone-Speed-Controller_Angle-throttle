# v261215와 S2의 동일 동역학 비교

[비행별 대화형 보고서](results/report.html) · [조건별 표](results/pairs.csv) · [27회 전체 기록](results/attempts.csv) · [해시와 설정](results/plan.json)

[R80 제어주기 지연 분석](results/timing/report.html) · [27회 시간 간격 통계](results/timing/intervals.csv)

## 입력과 실행

- 소프트웨어 시뮬레이션만 사용했다. build.sh는 v261215의 71ee410과 S2의 f3ec3e2에서 각각 verification/aero_support25의 제어기 및 ROS 2 노드와 config를 git archive로 추출했다. 두 버전 모두 동일한 CMake RelWithDebInfo 설정으로 빌드했다. 소스와 설정을 원본 커밋에 대조했다.
- 이전 시험의 외부 PX4 및 통신 에이전트 실행 파일을 사용할 수 없어 sitl/generated/compare15s2 안에서 별도로 복구했다. 기준 커밋은 baselines/sitl-2026-12-05/dependencies/versions.json을 사용했다. PX4에는 같은 디렉터리의 px4-runtime.patch와 gz-world.patch, dragtest_REF_ge9uy9qn 입력에 포함된 dds_topics.yaml을 적용했다. 에이전트는 ROS 2 Humble 환경의 Fast DDS·Fast CDR와 시스템 로거를 사용해 빌드했다. 이전 PX4와 바이너리 해시가 다르다. 이번 27회에서는 같은 새 실행 파일을 사용했다.
- launch.py는 보존한 각 dragtest 기체의 SDF, 플러그인, PX4 초기화 파일과 YAML을 복제했다. 두 버전의 제어기 및 관련 헤더만 교체했다. 실행 순서를 교대로 배치하고 루프백만 있는 격리 환경에서 한 대씩 시험했다. 원시 로그는 프로젝트의 sitl/runs/paired16_*에 있다. 메인 실행 폴더 선택과 제어기 및 설정 원본은 변경하지 않았다.
- 각 조건의 비행은 한 번씩 평가했다. S2 R80 첫 시도는 시각 이상으로 중단되어 한 번 더 실행했다. 첫 시도와 재시도를 모두 attempts.csv에 포함했다. 12개 검사 중 일부가 실패해도 기록했다. 안정적인 Hold 검사는 Hold 전환 후 31초 이상 관찰한 마지막 표본의 고도 편차가 0.3 m 미만이고 속력이 0.1 m/s 미만이어야 통과한다. 기준점은 Offboard 진입 시점이다.

## 결과 재계산

이 폴더에서 아래 명령을 순서대로 실행하면 저장된 원본 로그에서 결과를 다시 산출한다. 실행 파일과 입력 해시가 보존된 환경이 필요하다. 재빌드하면 해시가 달라질 수 있다.

```bash
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
python3 -B score.py
python3 -B crosscheck.py
python3 -B report.py
```

- 초기 10초 지표는 PX4 비행 모드 진입 시각을 기준으로 원본 ULog 위치 표본 전체를 사용했다. Gazebo는 진입 시각의 시뮬레이션 높이를 뺐다. 비교 보완용 공통 7초는 20 ms 간격으로 보간해서 계산했다.
- 속도 우선 진입 시각은 약 1 Hz 상태 로그에서 처음 확인된 시각이다. 실제 진입과 차이가 있을 수 있다. 85% 도달은 감속 전의 자세 설정값에서 쓰로틀이 84.99% 이상이 된 첫 원본 표본을 사용한다. 감속 시각은 제어기 로그, Offboard 구간은 ULog를 사용했다.
- 결과에는 추력 모델, 실시간 보정과 천이 제어의 차이가 모두 포함된다. 이전 S0 기준 비교와 구분한다. 회전수 초과는 자동 검사에 포함되지 않는다. 실기에서는 검증하지 않았다.
