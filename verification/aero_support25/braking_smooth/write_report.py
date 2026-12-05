from pathlib import Path
import json,hashlib,subprocess
ROOT=Path(__file__).resolve().parents[3];HERE=Path(__file__).resolve().parent
data=json.loads((HERE/'sitl_comparison.json').read_text())
before=data['baseline'];final=data['candidates'][-2:]
lines=['감속 추력 되돌림·고도 상승 개선 검증 — 2026-12-05',
'브랜치 feature/coordinated-transition-dob','',
'유지: 총추력 목표/상한85%, 공력25%, T022 SDF·모터·CT(J)·항력·스케줄러 바이너리.',
'유지: 계획감속1700m/전체경계2000m, enable 고도 캡처, 고도 조기감속5m/중단10m.',
'기본 고속 추력 하한25%,40deg/s 자세 변화율,0.6/s 추력 변화율도 유지.',
'',
'최종 변경:',
'1) 현재 총추력에서0.2초 동안 변화율로 도달 가능한 추력 범위의 자세 후보만 선택.',
'2) 모델 수평가속도와 제한된 잔차로0.2초 후 속도를 예측해 후보 공기력·필요 추력을 계산.',
'   예측시간은60→15m/s에서 부드럽게 해제. 실제 추력 출력은 기존 고도 보상/변화율 제한을 사용.',
'3) 속도 예측과 자세 선행이 중첩되지 않도록 recovery_lead_max를2.0→1.1로 제한.',
'새3개 설정을 포함한137개 사용자 값은 config/controller.yaml에서 시작 시 읽음.',
'두 예측시간은0초 초과0.5초 이하로 검사.',
'',
'비교 기준: 사용자 시험 '+Path(before['run']).name,
f"초기3초 최대 추력 재상승={100*before['early_thrust_rebound']['rise']:.3f}%p",
f"감속 최대 상승={before['brake_height_error_m']['max']:.4f}m",
f"최대전진={before['maximum_distance_m']:.3f}m /최대자세오차={before['brake_attitude_error_deg']['max']:.3f}deg",
'기준 시험의 Hold 관측은20.212초. 정상 복귀는 확인되지만30초 기준만 미충족.',
'']
for d in final:
 rebound=d['early_thrust_rebound'];height=d['brake_height_error_m']
 lines += ['최종 실제 시험 '+Path(d['run']).name,
 f"기준고도 {d['reference_height_m']:.4f}m /최고속도 {d['peak_kmh']:.3f}km/h",
 f"초기3초 추력 되돌림 {100*rebound['dip']:.3f}→{100*rebound['peak_after_dip']:.3f}% = {100*rebound['rise']:.3f}%p",
 f"기준 대비 되돌림 감소 {100*(1-rebound['rise']/before['early_thrust_rebound']['rise']):.1f}%",
 f"감속 고도오차 {height['min']:.4f}~{height['max']:.4f}m /최대상승 감소 {100*(1-height['max']/before['brake_height_error_m']['max']):.1f}%",
 f"감속 수직속도 {d['brake_vertical_up_mps']['min']:.3f}~{d['brake_vertical_up_mps']['max']:.3f}m/s",
 f"최대 자세오차 {d['brake_attitude_error_deg']['max']:.3f}deg /최소 모터 {100*d['brake_motor_min']:.3f}%",
 f"모터 상·하한 포화 {d['motor_upper_saturation_samples']}/{d['motor_lower_saturation_samples']}, 토크·추력 미달 {d['unachieved_torque_samples']}/{d['unachieved_thrust_samples']}",
 f"감속 시작 {d['brake_distance_m']:.3f}m /정상 Hold {d['hold_distance_m']:.3f}m /최대전진 {d['maximum_distance_m']:.3f}m",
 f"경계여유 {d['remaining_m']:.3f}m /Hold 관측 {d['hold_observed_s']:.3f}s",
 f"감속 최소전진속도 {d['brake_min_forward_mps']:.4f}m/s /Hold 이후 최대후퇴 {100*d['hold_max_backward_excursion_m']:.3f}cm",
 f"strict passed={d['passed']}, failures={d['strict_pass_failure_reasons']}",'']
lines += ['검증:',
'최종 같은 소스·바이너리·YAML의20m/50m 실제 PX4/Gazebo. domain91/UDP8891/고유 partition/무 MAVLink.',
'소프트웨어 기체만 자동 이륙. 일반 운용 제어기는 여전히 QGC 수동 이륙 후 enable.',
'최종15조건 축약 모델: 지연/명령지연/외력/잡음,2000m 이내 및 감속 역주행 없음.',
'큰 지연에서는1700m 이전 거리 보호 감속. 합성 균등 모터 피드백이므로 포화 검증은 실제 SITL로 구분.',
'직전 방식5조건 및 오래된 방식5조건 비교(동일 현재 튜닝에서 기능을 끈 비교).',
'C++48개 비정상 수치/예측시간 상한/피드백 유효성/포화 보호/저속 하한 해제/fault 리셋 검사.',
'ROS2 합성87항목, 실제 노드137개 YAML 수신 및 읽기전용 검사, 물리 파일 동일성 검사 통과.',
'자동 SITL 판정에 ULog 엄격 검사를 연결해 강제 Hold/경계 초과를 성공으로 오인하지 않게 수정.',
'',
'제외한 후보:',
'추력 도달시간0.1초만 사용:2km 경계 초과.',
'고속 하한34% 및 강한 감속:약2006m로 경계 초과.',
'추력 변화율 가속도 제한:되돌림과 자세오차 증가; 최종 소스에서 제거.',
'속도 예측+기존 최대선행2.0:50m에서는 개선됐으나 반복시험에서15.31도 이탈; 상한1.1로 제한.',
'관련 실패/중간 결과도 sitl_comparison.json에 보존. 전체 후보 통과를 주장하지 않음.',
'',
'한계:',
'감속 고도상승과 작은 추력 되돌림은 남아 있다. 완전히 평평한 고도/단조 추력이 아님.',
'최고속도300km/h에는 미달. 가속 제어는 이번 변경 대상이 아니므로 속도 증가를 주장하지 않음.',
'실제 Gazebo는 무풍. 외력 민감도는 축약 모델에서만 확인; 실기/돌풍/토크 외란 검증이 아님.',
'남은 거리 여유를 모든 외란에 대한 정지 보장으로 해석하지 않는다.',
'기존 Simulink SLX는 이번 변경 미반영.',
'',
'원본 ULog는 각 sitl/runs에 보관. 비교JSON에 해시, evidence/에 설정·그래프·제어기로그·manifest 저장.',
'재부팅 실행: 프로젝트 루트 SITL_재부팅_실행안내.md']
(HERE/'검증결과.txt').write_text('\n'.join(lines)+'\n')
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
files=['config/controller.yaml','verification/aero_support25/controller/aero_thrust_altitude_controller.hpp','verification/aero_support25/ros2/velocity_offboard/src/node.cpp','verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller']
manifest={'files':{p:sha(ROOT/p) for p in files},'final_runs':data['final_runs'],'physical_same':data['physical_files_unchanged'],'offline_cases':15,'adapter_checks':87,'yaml_parameters':137}
for d in final:
 run=Path(d['run'])
 assert sha(run/'controller')==sha(ROOT/files[-1])
 assert sha(run/'aero_thrust_altitude_controller.hpp')==sha(ROOT/files[1])
manifest['exact_final_binary_and_core_match_both_trials']=True
(HERE/'validation_manifest.json').write_text(json.dumps(manifest,indent=2))
print('Report and exact binary/source validation saved')
