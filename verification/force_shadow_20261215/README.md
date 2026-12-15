# 추력·항력 추정기 Shadow 검증

> S2 통합 전의 실험 기록이다. 아래 설명은 당시의 코드와 로컬 시험 자료를 기준으로 하며, 정리한 로그와 보고서는 저장소에 포함하지 않는다. 현재 실행 및 검증 방법은 [프로젝트 안내](../../README.md)를 따른다.

기존 AMAX 2D LUT 제어기는 그대로 실행한다. 진단기는 별도 프로세스이며 추정치를 CSV로만 기록한다. 제어기, DOB, 기체 모델 및 controller.yaml에 추정값을 전달하지 않는다. 기존 실행 경로로는 진단기가 시작되지 않는다.

[결과 보고서](results/report.html)에서 조건 버튼과 시간 슬라이더로 추력을 비교할 수 있다. 네트워크 연결은 필요 없다.

## 1. C++ 이식

- [adaptive_force_estimator.hpp](../aero_support25/controller/adaptive_force_estimator.hpp)는 기존 [Python 비교 모델](../thrust_estimation_20261215/separation/split.py)의 common 방법을 구현한다. 5 kg 가정과 AMAX LUT를 쓰는 고정된 시험 구성에 한정한다.
- 25 ms 시정수로 추력 명령의 응답을 근사한다. 8 ms마다 최근 최대 9개 표본을 사용해 속도 변화와 예측한 힘을 비교한다. 추력축에 수직인 성분으로 전체 항력 배율을 추정하고 축 방향 오차로 추력을 보정한다. 추력 보정은 절댓값 3 N까지 억제하고 6 N부터 전부 적용한다.
- 배율의 범위는 0.5~1.5다. 현재 오차로 갱신한 상태는 다음 시점부터 사용한다. 기체 항력, 로터 항력, 모터 및 프로펠러 상수를 각각 식별한 결과로 해석할 수 없다.

## 2. 진단 경로 분리

[shadow.cpp](shadow.cpp)는 ROS 2의 PX4 출력 4종을 구독한다. 명령을 발행하지 않는다. 네트워크를 격리한 SITL에서만 [driver.py](driver.py)가 실행한다. OFF는 기존 제어기만, REF는 같은 조건에 진단기를 추가한 구성이다. B80, X2, X3도 진단기를 켠다.

[실행 기록](results/attempts.jsonl)의 run 이름을 프로젝트 루트의 sitl/runs 아래에서 찾으면 원본 ULog와 모터 기록을 확인할 수 있다. Shadow 실행에는 shadow_samples.csv, shadow_commands.csv, shadow_events.csv도 있다. 동일한 실행 파일과 설정을 각 실행에서 확인한다. 두 번의 독립 비행은 센서 시각과 실행 시점이 달라 명령 이력이 완전히 같을 필요는 없다.

## 3. 기존 로그 재생

[compare.py](compare.py)는 기존 강건성 시험의 유효 로그 11건과 독립 항력 시험 13건을 [replay.cpp](replay.cpp)와 Python에 동일하게 입력한다. 입력을 시간 순서대로 처리해 계산 결과의 최대 절대 차이가 1e-7 미만인지 검사한다. 이전 분석에 저장한 조건별 평균 절대 오차와도 대조한다. [재생 요약](results/replay.csv)에 비행별 수치를 기록한다.

## 4. 새 SITL 시험

기준 조건 2건과 항력 변화 조건 3건을 새로 실행했다. B80은 기체 항력 80%, X2는 기체 항력·로터 항력·전진비 축을 각각 85%·115%·107%, X3은 115%·85%·93%로 지정한 기존 시험 구성을 재사용한다. 실기 연결이나 실기 명령 전송은 포함하지 않는다.

[score.py](score.py)는 수신한 데이터로 계산을 재현한다. Offboard 진입부터 감속 시작 전까지 Gazebo 모터 4개의 합산 추력과 비교한다. 모터의 기록 시각과 진단기 시각은 동일 커널의 단조 시계를 사용한다. 시뮬레이터 정답은 사후 평가에서만 사용한다.

- [비행 결과](results/flights.csv)의 available_lut_mae와 available_mae 단위는 N이다. 타이머 지연과 계산 시간을 반영한 시각 이전의 최신 결과만 대조한다. 파일 출력 및 별도 프로세스 간 전달 지연은 포함하지 않는다.
- [시간별 결과](results/live_trace.csv)의 live_N은 진단 시각 기준이다. ulog_N은 ULog를 다시 계산한 값이다. 표본 시각과 값이 달라 두 열은 서로 다를 수 있다. 8 ms는 진단 주기이며 모든 센서의 새 값이 8 ms마다 들어온다는 뜻은 아니다.
- [명령 이력](results/command_comparison.csv)은 Offboard 진입 시각을 맞춰 두 기준 비행의 공통 감속 전 구간을 20 ms마다 비교한다. [무결성 기록](results/audit.json)에 해시를 보관한다.
- 기존 비행 검사 결과와 회전수 경고는 별개다. 16,667 rpm 초과 사례가 있어 모터·프로펠러 실기 운용 적합성이나 피드백 적용 시 안정성을 판단하는 자료로 사용할 수 없다.

## 재검증

Ubuntu-22.04에서 이 디렉터리를 기준으로 실행한다. 기존 프로젝트의 SITL 환경, ROS 2 및 px4_msgs 빌드, Python 의존성과 이전 시험 원본, 해시를 고정한 제어기와 설정 파일이 필요하다. 검증에 assert를 사용하므로 Python 최적화 옵션을 사용하지 않는다.

```bash
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
bash build.sh
bash test.sh
python3 -B compare.py
python3 -B score.py
python3 -B report.py
```

격리된 SITL 비행을 준비한 환경에서만 `python3 -Bu live.py REF OFF B80 X2 X3`를 사용한다. 이미 완료된 항목은 건너뛴다. 미완료 비행이 있을 때는 score.py 실행 전에 해당 비행이 끝나야 한다. 빌드 산출물은 sitl/generated/shadow_build에 저장한다. 실행 당시의 진단기와 다른 바이너리로 빌드하면 원본 비행과의 해시 일치 검사가 실패할 수 있다.
