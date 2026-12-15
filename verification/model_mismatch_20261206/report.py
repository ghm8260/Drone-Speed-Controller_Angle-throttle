from pathlib import Path
import json,hashlib,shutil
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent
data=json.loads((HERE/'results.json').read_text())
order=['baseline','thrust90','thrust110','aero50','aero150','motor2x','motor4x','motor4x_repeat','combined90','combined90_repeat','combined80']
labels={'baseline':'기준','thrust90':'발생 추력 -10%','thrust110':'발생 추력 +10%',
 'aero50':'공력 계수 -50%','aero150':'공력 계수 +50%','motor2x':'모터 시정수 2배','motor4x':'모터 시정수 4배','motor4x_repeat':'모터 시정수 4배 반복',
 'combined90':'추력 -10% / 공력 -50% / 시정수 2배','combined90_repeat':'복합 -10% / -50% / 2배 재시험','combined80':'추력 -20% / 공력 -50% / 시정수 3배'}
reports=sorted(data['reports'],key=lambda r:order.index(r['case']))
def num(v,n=2):return '미도달' if v is None else f'{v:.{n}f}'
lines=['85% 추력 / 고정 제어기 모델 / 기체 모델 오차 검증','시험일: 2026-12-06 KST','',
 '목적: 실제 기체 특성과 내부 모델이 다를 때 기존 제어기 전체가 임무를 수행하는지 확인한다.',
 '외란 보상 단독의 기여를 분리한 ON/OFF 비교는 아니며, PI·협조 제어·보호 기능을 포함한 결과다.',
 '', '고정 조건',
 '- 제어기 실행 파일·C++ 소스·YAML을 모든 시험에서 동일하게 유지.',
 '- 추력 명령/상한 0.85, 기준 고도는 RC Offboard 진입 시 캡처. 시험 이륙 고도 50m.',
 '- 계획 감속 1700m, 전진 경계 2000m, 고도 조기 감속 5m / 보호 중단 10m.',
 '- 수직 외란 보상 한계 ±1.5m/s², 시정수 0.7s. 기존 수직속도 보호도 유지.',
 '- 내부 공력 모델 및 Gazebo 기류 수직 성분 배율 0.25 유지. 추가 모터 출력 재배분 OFF.',
 '- 기존 PX4 자세/각속도 제어와 배분, CT(J) 표, 명령→회전속도 변환, 질량·관성 고정.',
 '- 실제 FC와 분리: ROS domain91 / localhost XRCE8891 / 시험별 Gazebo partition / 모사 RC 입력.',
 '', '변경 방법',
 '- 발생 추력: 물리 모터 plugin의 motorConstant만 변경. 스케줄러 역변환 계수는 변경하지 않음.',
 '  반작용 토크는 기존 모터 모델 관계에 따라 추력 변화의 영향을 함께 받음.',
 '- 공력: 기체 cda_x/y/z와 로터 항력 계수를 함께 배율 변경. 기류 평행/수직 힘 모두 영향.',
 '  따라서 공력 50% 시험은 지구 기준 위쪽 힘만 절반으로 만드는 시험이 아님.',
 '  기류 수직 성분 25% 투영 방식과 rollingMomentCoefficient는 유지.',
 '- 모터 응답: 실제 모터의 상승/하강 1차 지연 시정수만 배율 변경.',
 '  기준 12.5/25ms → 2배 25/50ms, 4배 50/100ms. 내부 추정 지연은 고정.',
 '- 변경은 각 실행 폴더의 복사 SDF에만 적용. 기본 모델/설정 변경 없음.',
 '', '판정',
 '- 계획 임무 통과: 1700m 부근 계획 감속 + 고도 ±5m 이내 + 2000m 미만 정지 + 정상 Hold 인계.',
 '- 정지: 수평속도 ≤0.1m/s 연속 1초. Hold 후 30초 이상 관측 및 최종 고도 오차 <0.3m 확인.',
 '- 보호 중단 후 Hold로 넘어간 경우를 정상 감속 인계로 판정하지 않음.',
 '- 외란 한계 근접: |추정값|≥1.45m/s². 1Hz 진단 표본 기준이며 내부 포화 시간의 정확한 비율이 아님.',
 '- 고도/최대 전진은 Offboard 진입 이후 Hold 관찰 종료까지 포함. 감속 위치는 로그 시간 정렬 근사값.',
 '',f"모든 시험 제어기 바이너리·설정·소스 동일: {data['controller_identical_across_runs']}",
 '', '조건 | 최대속도 km/h | 고도 최저~최고 m | 외란 추정 범위 m/s² | 감속 시작 m | 정지 m | 정상 인계 | 계획 임무']
for r in reports:
 if not r.get('flight_entered'):lines.append(labels[r['case']]+' | Offboard 진입 실패');continue
 dob=r.get('dob_all',{}).get('range_mps2',[None,None]);h=r['height_delta_m']
 lines.append(' | '.join([labels[r['case']],num(r['peak_speed_kmh']),f'{h[0]:+.2f}~{h[1]:+.2f}',f'{num(dob[0])}~{num(dob[1])}',num(r['brake_forward_m']),num(r['stopped_forward_m']),str(r['normal_handover']),str(r['passed_requested_mission'])]))
lines+=['','결과 해석 및 개선 우선순위',
 '1. 추력 계수 ±10%에서는 고도 유지·정상 Hold가 가능했다. +10% 조건은 정지 예산 때문에 1683m에서 조기 감속했다.',
 '2. 공력 계수 -50%에서는 외란 추정값이 -1.5m/s²에 붙었고 최대 7.45m 하강했다. 709m 조기 감속 후 정상 인계했으나 계획 임무는 실패다.',
 '   이 구간에서 회복 목표 피치 약 -66도에 대해 실제 명령은 -67.41도로 고정됐다. coordination_scale=0 기록과 코드의 절대 고도 예측 가드가 일치한다.',
 '   보상 한계 확대만으로 해결된다고 단정할 수 없다. 범위 밖에서도 고도 회복 방향의 자세 변경을 허용하는 방식 검토가 우선이다.',
 '3. 모터 시정수 4배는 2회 모두 정상 복귀했지만 최대 전진 기준 잔여 거리가 약 0.70m/0.36m뿐이다. 충분한 거리 강인성이 확보됐다고 볼 수 없다.',
 '   모터/자세 응답 불확실성을 반영한 정지 거리 여유 또는 더 이른 감속이 필요하다.',
 '4. 복합 -10%/-50%/2배 최초 시험은 steady_dt=0.101131s의 fault3으로 중단됐다. 로그 분석 병행 없이 재시험한 결과 fault3은 없었지만 고도/수직속도 제한으로 중단됐다.',
 '   최초 주기 초과의 원인을 분석 부하로 단정하지 않는다. 재시험은 물리 모델 오차만으로도 임무 실패가 발생함을 보여준다.',
 '5. 복합 재시험과 -20%/-50%/3배 시험은 정상 인계가 아니며, Hold 전환 약31초 후에도 속도가 약5m/s였다.',
 '   각각 최대 16.76m/15.31m 하강했다. 중단 기준 10m는 실제 고도 손실의 상한을 보장하지 않는다.',
 '   큰 수직속도에서 보호 중단할 때의 PX4 인계와 고도 회복 동작도 별도로 개선·검증해야 한다.',
 '6. 이번에는 제어기를 수정하지 않았다. 시험 실패를 해결하거나 실기 적용 준비가 완료됐다고 주장하는 결과가 아니다.',
 '', '시험별 상세']
for r in reports:
 lines += ['',labels[r['case']],f"실행 폴더: {r['run']}",f"SDF/라이브러리/소스 스냅샷 해시 일치: {r['snapshot_hashes_match']}",f"실제 물리 추력 계수 감사 통과: {r['physical_motor_kT_verified']}"]
 for key in ['brake_reasons','disable_reasons','max_forward_m','boundary_margin_m','retreat_m','hold_observed_s','last_height_error_m','last_speed_mps','motor_zero_samples_brake','motor_max_samples_offboard','failsafe','pitch_failure','dob_accel','dob_brake','transition_freeze_outside_corridor']:
  lines.append(f'{key}: {r.get(key)}')
lines+=['','해석 범위',
 '각 조건 1회, 모터 시정수 4배와 시간 주기 초과가 발생한 복합 조건은 재시험했다. 모든 조합이나 실제 기체 성능을 보장하지 않는다.',
 '풍속/돌풍, 센서 편향, 배터리 저하, 프로펠러 비대칭, 통신 오류 등은 추가하지 않았다.',
 '기본 CT(J) 곡선의 형상 오차도 이번 시험에서는 바꾸지 않았다.',
 '정규화 명령 85%는 실제 추력 85% 또는 모든 모터의 15% 제어 여유를 뜻하지 않는다.',
 '실기 적용 전 개별 추진기 데이터와 비행 로그에 근거한 모델 확인이 필요하다.',
 '', '재실행 (WSL, 다른 SITL 종료 후)',
 'cd ~/Px4_velocity', 'source sitl/env.sh','export ROS_DOMAIN_ID=91',
 'python3 -u verification/model_mismatch_20261206/run_matrix.py',
 'python3 verification/model_mismatch_20261206/analyze.py',
 'python3 verification/model_mismatch_20261206/report.py',
 '시험은 로컬 SITL을 자동 이륙시키며 실제 FC에는 연결하지 않는다.']
(HERE/'검증결과.txt').write_text('\n'.join(lines)+'\n',encoding='utf-8')
fig,axes=plt.subplots(2,2,figsize=(14,9),constrained_layout=True)
for i,r in enumerate(reports):
 f=Path(r['run'])/'mismatch_series.json'
 if not f.exists():continue
 s=json.loads(f.read_text());color=plt.get_cmap('tab20')(i)
 axes[0,0].plot(s['t'],s['speed_kmh'],label=r['case'],color=color)
 axes[0,1].plot(s['t'],s['height_error_m'],color=color)
 axes[1,0].plot(s['dob_t'],s['dob'],color=color)
 axes[1,1].plot(s['t'],s['forward_m'],color=color)
for ax,title,y in zip(axes.flat,['Speed','Height error from captured reference','Vertical disturbance estimate (1 Hz)','Forward distance from entry'],['km/h','m','m/s2','m']):
 ax.set(title=title,xlabel='Seconds after Offboard entry',ylabel=y);ax.grid(alpha=.25)
for y in [-5,5]:axes[0,1].axhline(y,color='black',ls='--',lw=.8)
for y in [-1.5,1.5]:axes[1,0].axhline(y,color='black',ls='--',lw=.8)
for y in [1700,2000]:axes[1,1].axhline(y,color='black',ls='--',lw=.8)
axes[0,0].legend(fontsize=8,ncol=2)
fig.suptitle('Fixed controller / 85% command / plant-only model mismatch — SITL')
fig.savefig(HERE/'trajectory_comparison.png',dpi=160);plt.close(fig)
# Deliver concise evidence to the shared Windows workspace; raw ULogs stay in WSL.
target=Path('/mnt/c/Users/ninano-131/Documents/PX4_velocity/analysis/model_mismatch_20261206');target.mkdir(exist_ok=True)
for name in ['results.json','matrix_execution.json','검증결과.txt','trajectory_comparison.png','sitl_test.py']:
 if (HERE/name).exists():shutil.copy2(HERE/name,target/name)
print('Report:',target/'검증결과.txt')
