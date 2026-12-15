#!/usr/bin/env python3
from pathlib import Path
import ast,csv,hashlib,json,math,re,runpy,shutil,subprocess,tarfile
ROOT=Path(__file__).resolve().parents[1];STAGE=ROOT/'delivery/staging'
SIM=STAGE/'T022_simulation_handoff'
result=json.loads((SIM/'sim/sitl_results.json').read_text());assert result['passed'],result
run=Path(result['run'])
node=ROOT/'verification/aero_support25/ros2/velocity_offboard/src/node.cpp'
assert (run/'node.cpp').read_bytes()==node.read_bytes(),'SITL used a different node'
synthetic=json.loads((ROOT/'verification/rc_switch/adapter_results.json').read_text());assert synthetic['passed']
assert len(synthetic['checks'])>=18
runpy.run_path(str(ROOT/'delivery/create_packages.py'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
text=(run/'controller.log').read_text()
captures=re.findall(r'RC Offboard entry confirmed; captured h=([\d.+-]+) x=([\d.+-]+) y=([\d.+-]+) yaw=([\d.+-]+)',text)
h,x,y,yaw=map(float,captures[1])
trace=list(csv.DictReader((run/'rc_trace.csv').open()))
events=re.findall(r'\[WARN\] \[([\d.]+)\].*Controlled recovery: planned braking distance reached',text)
if events:
 t=float(events[0]);nearest=min((r for r in trace if r['segment']=='full'),key=lambda r:abs(float(r['t'])-t))
 result['full_flight_metrics']['brake_start_m_event_aligned']=(float(nearest['x'])-x)*math.cos(yaw)+(float(nearest['y'])-y)*math.sin(yaw)
 result['full_flight_metrics']['brake_event_alignment_error_s']=abs(float(nearest['t'])-t)
report={'date_kst':'2026-12-06','passed':True,'source_node_sha256':sha(node),
 'synthetic':synthetic,'portable_sitl':result,
 'core_unchanged':{},'model_unchanged':sha(SIM/'sim/model_bundle/simulation/t022/model.sdf')==sha(Path('/home/ghm8260/tracking/project/simulation/t022/model.sdf')),
 'limitations':['No physical RC/RF test','No CUAV Nora+ flight','No Raspberry Pi ARM64 build or load test',
 'Portable package rebuilt and run on the existing WSL dependency installation; clean OS online installer not executed',
 'PX4/Agent binaries reused from verified local dependencies; source commits and runtime patches supplied']}
for f in (ROOT/'verification/aero_support25/controller').glob('*.hpp'):
 report['core_unchanged'][f.name]=subprocess.check_output(['git','-C',str(ROOT),'show','HEAD:'+str(f.relative_to(ROOT))])==f.read_bytes()
assert all(report['core_unchanged'].values()) and report['model_unchanged']
m=result['full_flight_metrics']
summary=f"""조종기 Offboard 진입 및 전달 패키지 검증 — 2026-12-06 KST

합성 DDS 시험: {len(synthetic['checks'])}개 통과.
PX4/Gazebo: RC 첫 진입 → 수동 OFF/Hold → 재진입 → 정상 장거리 감속/Hold → ON 유지 잠금 → OFF/ON 재진입 → 수동 해제 통과.
물리 조종기를 연결한 시험은 아니며 localhost RC_CHANNELS_OVERRIDE가 PX4의 RC 처리 경로를 통과했다.
제어기는 Offboard 진입/시동/이륙 명령을 전송하지 않았다. 자동 시험 도구만 시뮬레이터에 이륙을 요청했다.

추력85%, 공기력25%, 원본T022 모델/제어 계산 코어 유지.
최대 속도: {m['max_speed_kmh']:.2f} km/h
기준 고도 대비 변화: {m['height_min_delta_m']:.3f} ~ +{m['height_max_delta_m']:.3f} m
감속 시작 위치(이벤트와 위치 샘플 정렬): {m.get('brake_start_m_event_aligned',float('nan')):.2f} m
정지 위치(속도0.1m/s 이하 1초 유지, 자동Hold 후 확인): {m['stopped_forward_m']:.2f} m
전체 최대 전진 거리: {m['max_forward_m']:.2f} m
마지막 고도 오차: {m['last_height_error_m']:.3f} m
마지막 수평 속도: {m['last_speed_mps']:.4f} m/s
최소 전진 속도: {m['minimum_forward_velocity_mps']:.4f} m/s (미세 음의 값까지 완전 0은 아님)
정상 Hold 후 31초 관측.

추가 보완: PX4 nav_state가 RC ON 샘플보다 먼저 도착하는 경우를 rc_feedback_timeout_s 이내에서 기다린다.
대기 만료/전환 미확인/RC 상실/ON 유지 재시작 방지도 합성 시험으로 검증했다.

미검증: 실제 FC 버전 호환, Pi5 ARM64 빌드 및 실시간 부하, 실제 RF/수신기, 실기 비행.
깨끗한 OS에서 온라인 설치 전체를 새로 수행한 결과는 아니다.
"""
OUT=Path('/mnt/c/Users/ninano-131/Documents/PX4_velocity/delivery');OUT.mkdir(parents=True,exist_ok=True)
archives={}
for kind in ['controller','simulation']:
 root=STAGE/('T022_'+kind+'_handoff');e=root/'evidence';e.mkdir(exist_ok=True)
 (e/'verification_summary.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
 (e/'검증결과.txt').write_text(summary)
 shutil.copy2(ROOT/'verification/rc_switch/adapter_results.json',e/'adapter_results.json')
 shutil.copy2(ROOT/'verification/rc_switch/adapter_test.log',e/'adapter_test.log')
 if kind=='simulation':
  for name in ['controller.log','px4_console.log','rc_trace.csv','automated_result.json']:
   shutil.copy2(run/name,e/name)
  logs=sorted((run/'log').rglob('*.ulg'))
  if logs:shutil.copy2(logs[-1],e/'flight.ulg')
 tops={'controller','ros2','config','interfaces','scripts','tests','evidence','versions.json','README_KO.txt','INSTALL_KO.txt','RUN_AFTER_REBOOT_KO.txt','THIRD_PARTY.txt'}
 if kind=='simulation':tops.add('sim')
 def allowed(f):
  rel=f.relative_to(root);parts=rel.parts
  if parts[0] not in tops or '__pycache__' in parts:return False
  if parts[:3]==('ros2','velocity_offboard','config'):return False
  if parts[0]=='sim' and f.name in ['latest_validation.txt','sitl_results.json']:return False
  if parts[0]=='tests' and f.suffix in ['.log','.json']:return False
  return f.is_file() and not f.is_symlink()
 files=sorted(f for f in root.rglob('*') if allowed(f))
 for f in files:
  if f.suffix=='.py':ast.parse(f.read_text(),filename=str(f))
  if f.suffix=='.sh':subprocess.run(['bash','-n',str(f)],check=True)
 (root/'SHA256SUMS').write_text(''.join(f'{sha(f)}  {f.relative_to(root).as_posix()}\n' for f in files))
 files.append(root/'SHA256SUMS')
 archive=OUT/(root.name+'.tar.gz')
 with tarfile.open(archive,'w:gz',compresslevel=6) as tar:
  for f in files:tar.add(f,arcname=str(Path(root.name)/f.relative_to(root)),recursive=False)
 # Verify every delivered file by reading it back from the compressed archive.
 with tarfile.open(archive,'r:gz') as tar:
  for f in files:
   member=tar.getmember(str(Path(root.name)/f.relative_to(root)))
   assert member.isfile() and not member.issym()
   assert hashlib.sha256(tar.extractfile(member).read()).hexdigest()==sha(f)
 archives[archive.name]={'sha256':sha(archive),'size_bytes':archive.stat().st_size,'files':len(files)}
(OUT/'검증결과.txt').write_text(summary)
(OUT/'verification_summary.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
(OUT/'packages.json').write_text(json.dumps(archives,indent=2))
(OUT/'SHA256SUMS').write_text(''.join(f"{v['sha256']}  {k}\n" for k,v in archives.items()))
(OUT/'먼저읽기.txt').write_text('T022_controller_handoff.tar.gz: Raspberry Pi/실제 PX4 설치 담당자용 소스. 실기 검증 완료본이 아닙니다.\nT022_simulation_handoff.tar.gz: 독립 WSL/PX4/Gazebo 재현용. T022 모델/플러그인/가상RC/자동시험 포함.\n각 압축파일의 README_KO.txt → INSTALL_KO.txt → RUN_AFTER_REBOOT_KO.txt 순서로 읽으세요.\n실제 설치는 수행하지 않았고, 기존 WSL에서 전달용 폴더를 새로 빌드하여 RC 비행 시험을 통과했습니다.\n원본 작업 위치는 /home/ghm8260/Px4_velocity이며 Windows에는 전달 산출물만 저장했습니다.\n')
(ROOT/'verification/rc_switch/verification_summary.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
(ROOT/'verification/rc_switch/검증결과.txt').write_text(summary)
print(json.dumps(archives,indent=2));print(summary)
