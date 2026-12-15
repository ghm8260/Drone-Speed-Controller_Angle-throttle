from pathlib import Path
import json,hashlib,re,shutil,subprocess
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
data=json.loads((HERE/'results.json').read_text());reports={r['case']:r for r in data['reports']}
assert set(reports)=={'thrust70','thrust130'}
assert data['controller_identical_across_runs']
assert all(r['snapshot_hashes_match'] and r['physical_motor_kT_verified'] for r in reports.values())
baseline=json.loads((ROOT/'verification/model_mismatch_20261206/results.json').read_text())
fixed=next(r for r in baseline['reports'] if r['case']=='baseline')['fixed_hashes']
assert all(r['fixed_hashes']==fixed for r in reports.values())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
manifest=json.loads((Path(reports['thrust70']['run'])/'manifest.json').read_text())
checks={'controller_identical_to_previous_baseline':True,
 'source_model_unchanged':sha(manifest['source_model'])==manifest['model_mismatch']['source_model_sha256'],
 'source_config_unchanged':sha(manifest['controller_config']['source'])==manifest['controller_config']['source_sha256']}
ps=subprocess.run(['ps','-eo','pid,comm,args'],capture_output=True,text=True,check=True).stdout.splitlines()
checks['remaining_simulation_processes']=[s for s in ps if any(k in s for k in ['px4_sitl_default/bin/px4','gz sim -s','MicroXRCEAgent udp4','/controller --ros-args'])]
(HERE/'final_checks.json').write_text(json.dumps(checks,indent=2))
lines=['발생 추력 ±30% 모델 오차 검증 — 2026-12-06 KST','',
 '결론: 두 조건 모두 기존 제어기로 정상 고속 비행·1700m 감속·2000m 이내 정상 Hold 임무를 수행하지 못했다.',
 '가속 진입 자체가 완료되지 않아, 고속 순항 중 ±30% 추력 오차의 허용 범위를 입증한 시험은 아니다.',
 '', '시험 조건',
 '- 기존 제어기 실행 파일·소스·YAML·내부 모델을 이전 기준 시험과 바이트 동일하게 유지.',
 '- 목표/상한 추력 85%, 공력25% 배율·항력 계수·모터 시정수·CT(J)·명령 변환은 고정.',
 '- 물리 모터 motorConstant만 0.7배/1.3배. 스케줄러 역변환 motor_constant는 고정해 오차 상쇄 방지.',
 '- 4개 모터를 동일하게 변경. 반작용 토크는 기존 모터 모델 관계에 따라 영향받음.',
 '- 50m 이륙 후 RC Offboard 진입, 진입 고도/위치 캡처. 실제 FC 연결 없는 격리 SITL.',
 '- 각 조건 1회. 수직 외란 추정 진단 1Hz, 한계 ±1.5m/s².',
 '', '조건 | 최대속도 km/h | 고도 최저~최고 m | 실제 출력 명령 범위 % | 외란 추정 범위 m/s² | 정상 인계']
for key,name in [('thrust70','발생 추력 -30%'),('thrust130','발생 추력 +30%')]:
 r=reports[key];h=r['height_delta_m'];u=r['collective_range'];d=r['dob_all']['range_mps2']
 lines.append(f"{name} | {r['peak_speed_kmh']:.2f} | {h[0]:+.2f}~{h[1]:+.2f} | {u[0]*100:.2f}~{u[1]*100:.2f} | {d[0]:+.3f}~{d[1]:+.3f} | {r['normal_handover']}")
 lines.extend([f"실행 폴더: {r['run']}",f"복구 시작: 진입 후 {r['brake_elapsed_s']:.3f}s / 전진 {r['brake_forward_m']:.3f}m / {r['brake_reasons']}",
  f"최대 전진 {r['max_forward_m']:.3f}m; 종료 사유 {r['disable_reasons']}",
  f"Hold 관측 {r['hold_observed_s']:.2f}s 후 속도 {r['last_speed_mps']:.3f}m/s, 기준 고도 오차 {r['last_height_error_m']:+.3f}m",''])
lines+=['원인 분석',
 '1) -30%: 진입 약0.69초 만에 수직속도 조기 복구. 외란 추정 하한에 접근했고, 출력이 약26.41%에서 제한됐다.',
 '   모델상 상승가속도 요구는 기본 제한2.5 + 외란보상1.5 = 약4m/s². 실제 -30% 기체는 이 명령으로 수평 자세에서도 충분한 상승 여유를 확보하지 못했다.',
 '   이 기체의 무풍 수평 호버 명령은 근사적으로18.8%/0.7=26.86%이며 실제 로그 출력보다 높다. 실제 중력 및 공력을 고려하면 근삿값과 조금 다르다.',
 '   출력85%라는 하드웨어 명령 여유가 있었지만 제어 계산이 이를 필요한 만큼 사용하지 못했다. 고도 보호 중단 후 최대11.38m 하강, 기준 고도로 회복하지 못함.',
 '2) +30%: 목표자세 계산이78.5도 제한에 걸려 eq_limited=1이 지속. 전환 진행률이약3.2%에서 멈췄고, 40초 시험 시간 제한으로 복구 시작.',
 '   호버 상태에서 출력은약14.45%로 안정됐지만, 정상 인계에는 |u-0.188|<=0.025 조건이 있다. 약14.45%는 허용범위16.3~21.3% 밖이다.',
 '   마지막 복구 구간은 속도·수직속도·고도·자세가 작은 상태였지만 위 추력 조건을 만족하지 못했다. 70초 복구 제한 후 fault5(TransitionTimeout)로 Hold 요청.',
 '   고도 변화는+0.69m 이내이나, 정상 고속 비행이나 정상 인계 성공으로 볼 수 없다.',
 '', '해석',
 '- 물리 추진력이 부족해서 85%를 모두 사용해도 실패한 시험이 아니다. 두 조건 모두 목표85%까지 출력 전환하지 못했다.',
 '- 초기 실제 호버 출력과의 연속성, 모델 오차 때의 추력/가속도 제한, 중간 출력에서 가능한 자세 전환, 고정 호버값에 묶인 인계 조건의 개선이 필요하다.',
 '- 이번에는 검증만 했으며 제어기·기본 모델·기본 설정을 수정하지 않았다. 실기 검증은 아니다.',
 '', '재실행 (기존 SITL 종료 후)', 'cd ~/Px4_velocity','source sitl/env.sh','export ROS_DOMAIN_ID=91',
 'python3 -u verification/thrust30_20261206/run_matrix.py thrust70 thrust130',
 'python3 verification/thrust30_20261206/analyze.py','python3 verification/thrust30_20261206/report.py',
 '', '최종 확인',json.dumps(checks,ensure_ascii=False,indent=2)]
(HERE/'검증결과.txt').write_text('\n'.join(lines)+'\n',encoding='utf-8')
fig,ax=plt.subplots(1,2,figsize=(12,4),constrained_layout=True)
for key,label in [('thrust70','Actual thrust -30%'),('thrust130','Actual thrust +30%')]:
 s=json.loads((Path(reports[key]['run'])/'mismatch_series.json').read_text())
 ax[0].plot(s['t'],s['height_error_m'],label=label)
 ax[1].plot(s['dob_t'],s['dob'],label=label)
ax[0].set(title='Height error from captured reference',xlabel='Seconds after Offboard',ylabel='m')
ax[1].set(title='Vertical disturbance estimate (1 Hz)',xlabel='Seconds after Offboard',ylabel='m/s2')
for y in [-1.5,1.5]:ax[1].axhline(y,color='black',ls='--',lw=.8)
for y in [-10,-5,5,10]:ax[0].axhline(y,color='black',ls='--',lw=.6,alpha=.4)
for a in ax:a.grid(alpha=.2);a.legend()
fig.savefig(HERE/'thrust30_comparison.png',dpi=150);plt.close(fig)
win=Path('/mnt/c/Users/ninano-131/Documents/PX4_velocity/analysis/thrust30_20261206')
for name in ['results.json','matrix_execution.json','final_checks.json','검증결과.txt','thrust30_comparison.png','sitl_test.py']:shutil.copy2(HERE/name,win/name)
print(json.dumps(checks,indent=2));print(win/'검증결과.txt')
