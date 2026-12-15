"""Offline comparison dashboard for 13 matched SITL cases."""
import json,html,math,re
from pathlib import Path
import pandas as pd,numpy as np
from launch import R,HERE,cases,history,read,sha,freeze
def fmt(n,d=3,sign=False):
    if not np.isfinite(n):return '—'
    return format(n,('+' if sign else '')+',.'+str(d)+'f')
def table(head,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+c+'</th>' for c in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def casebutton(k):return '<button data-key="'+k+'">'+k+'</button>'
def pair(k,col,d=3):
    return fmt(a.loc[k,col],d)+' → '+fmt(b.loc[k,col],d)
def change(k,col,d=3):
    n=b.loc[k,col]-a.loc[k,col]
    return '<span class="'+('inc' if n>0 else 'dec')+'">'+fmt(n,d,True)+'</span>'
freeze()
v=pd.read_csv(R/'metrics.csv')
complete=[k for k in cases if k in v.case.values]
a=v[v.variant=='baseline'].set_index('case').loc[complete]
b=v[v.variant=='feedback'].set_index('case').loc[complete]
assert len(v)==len(complete)*2
assert a.index.equals(b.index)
assert (a.checks==12).all() and (b.checks==12).all()
assert (b.update_pct>90).all()
timelines=pd.read_csv(R/'traces.csv')
groups={'전체':complete,'단독·조합 항력 및 기준':[k for k in complete if not k.startswith('X')],'전진비 복합':[k for k in complete if k.startswith('X')]}
items=[
('first10_abs','초기 10초 최대 절대 고도 편차','m',3),
('first10_min','초기 10초 최저 고도 편차','m',3),
('first10_max','초기 10초 최고 고도 편차','m',3),
('first10_rms','초기 10초 고도 편차 RMS','m',3),
('tr_abs','속도 우선 진입 전 최대 절대 고도 편차','m',3),
('first10_vz','초기 10초 최대 절대 수직속도','m/s',3),
('recover_s','최대 편차부터 ±0.20 m 복귀까지','s',3),
('target_s','쓰로틀 85% 최초 도달','s',3),
('priority_s','속도 우선 최초 기록','s',2),
('pitch_ripple','초기 피치 단기 변동 RMS','°',4),
('pitch_sp_ripple','초기 피치 명령 단기 변동 RMS','°',4),
('u_ripple_pp','초기 쓰로틀 명령 단기 변동 RMS','%p',4),
('h_priority_rms','10~25초 고도 편차 RMS','m',3),
('locked_rms','12~25초 속도 우선 고도 편차 RMS','m',3),
('locked_abs','12~25초 속도 우선 최대 절대 고도 편차','m',3),
('locked_dob','12~25초 속도 우선 DOB 출력 RMS','m/s²',3),
('locked_cmd_pp','12~25초 최대 쓰로틀 목표 오차','%p',5),
('priority_ripple','10~25초 피치 단기 변동 RMS','°',4),
('priority_cmd_err_pp','10~25초 쓰로틀 목표 평균 절대 오차','%p',5),
('dob_rms','감속 전 수직 DOB 출력 RMS','m/s²',3),
('dob_steady_rms','10~25초 수직 DOB 출력 RMS','m/s²',3),
('peak_kmh','최고 수평속도','km/h',2),
('full_abs','Hold 관찰 포함 최대 절대 고도 편차','m',3),
('brake_s','감속 시작','s',2),
('stop_m','정지 위치','m',2),
('last_speed','Hold 관찰 종료 속도','m/s',3),
('last_h','Hold 관찰 종료 고도 편차','m',3)]
summary=[]
for group,keys in groups.items():
    if not keys:continue
    for col,label,unit,d in items:
        x=a.loc[keys,col];y=b.loc[keys,col];ok=x.notna()&y.notna()
        diff=(y-x)[ok]
        summary.append(dict(group=group,metric=col,label=label,unit=unit,n=int(ok.sum()),baseline=x[ok].mean(),feedback=y[ok].mean(),delta=diff.mean(),lower=int((diff<0).sum()),higher=int((diff>0).sum()),precision=d))
agg=pd.DataFrame(summary)
agg.to_csv(R/'aggregate.csv',encoding='utf-8-sig',index=False)
trials=history()
plan=read(R/'serial_plan.json')
def meanpair(col,d=3):return fmt(a[col].mean(),d)+' → '+fmt(b[col].mean(),d)
page="""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>PX4_velocity | 보정 전후 폐루프 비교</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2f6;color:#173247;font:15px/1.7 'Malgun Gothic','Noto Sans KR',sans-serif;font-variant-numeric:tabular-nums}main{max-width:1250px;margin:auto;padding:25px 3vw 55px}h1,h2,h3{line-height:1.35;letter-spacing:-.04em}h1{font-size:clamp(24px,3vw,38px);margin:10px 0 15px}h2{font-size:22px;margin:0 0 14px}p{margin:9px 0}header,section{padding:24px;margin:15px 0;background:white;border:1px solid #d9e4ea;border-radius:14px}header{border-top:6px solid #0a7167}b,a,.dec{color:#006a58}.inc{color:#aa480b}small,aside,footer{color:#52697a;font-size:13px}aside{margin:10px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(211px,1fr));gap:12px}.stat{border-radius:12px;background:#fff;padding:14px 18px;border:1px solid #d9e4ea}.stat b{display:block;font-size:23px}.caution{padding:14px;border-left:4px solid #c18230;background:#ffefd9;color:#714718}.scroll{overflow:auto}table{border-collapse:collapse;min-width:100%;white-space:nowrap;font-size:14px}th,td{text-align:right;padding:7px 9px;border-bottom:1px solid #e2e9ee}th:first-child,td:first-child{text-align:left}th{background:#eef4f8}button{background:#f4f8fc;color:#21435e;font:inherit;cursor:pointer;border:1px solid #bed2e0;border-radius:6px;padding:4px 10px}button[aria-pressed=true]{background:#03675b;color:white}nav{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin:10px 0}input{flex:1;min-width:120px}svg{width:100%;min-width:730px;display:block;cursor:crosshair}svg text{font-size:14px;fill:#415f73}summary{cursor:pointer;font-weight:bold}details{margin:15px 0}output{font-size:14px;display:block;min-height:32px;line-height:1.6}code{font-size:12px;word-break:break-all}.label{background:#e9f5ef;color:#115a4e;font-size:13px;display:inline-block;padding:4px 11px;border-radius:5px}footer a{display:inline-block;padding-right:12px}
</style></head><body><main><header><span class="label">SITL　/　2026.12.16　/　v261216</span>
<h1>실시간 추력·전체 항력 보정 전후 비행 비교</h1>
<p>기존 2D LUT 제어기와 C+ 추력 보정 및 전체 항력 배율을 함께 적용한 제어기를 비교했다. 피치와 쓰로틀을 결정하는 힘 예측, 예측 시뮬레이션, 수직 외란 관측기(DOB)의 기준 모델에 같은 보정 결과를 사용했다. 동역학과 설정, 게인, 거리 제한, Hold 절차는 유지했다.</p>"""
page+=f'<p>선정 조건 {len(complete)}개 각각에서 기존 로그 한 건과 새 비행 한 건을 대조했다. 각 열은 기존 → 보정 순서다. 한 조건에서 관측한 작은 차이는 스케줄링과 센서 시각 차이의 영향도 받는다.</p></header><div class="grid">'
for label,val,tip in [('자동 검사 통과',f'{int(a.passed.sum())} → {int(b.passed.sum())}건','비행당 12개 검사'),('초기 최대 고도 편차',meanpair('first10_abs')+' m','진입 후 10초 · 조건별 최대 절댓값 평균'),('85% 도달 시간',meanpair('target_s',2)+' s','최초 도달한 비행 기준'),('감속 전 DOB 출력 RMS',meanpair('dob_rms'),'단위 m/s² · 약 1 Hz 상태 기록')]:
    page+=f'<div class="stat">{label}<b>{val}</b><small>{tip}</small></div>'
page+='</div>'
page+='''<section><h2>1 · 주요 결과</h2>'''
page+=f'<p>초기 최대 고도 편차가 작아진 조건은 {int((b.first10_abs<a.first10_abs).sum())}개, 커진 조건은 {int((b.first10_abs>a.first10_abs).sum())}개였다. 10~25초 고도 오차 RMS는 {meanpair("h_priority_rms")} m, 최고속도는 {meanpair("peak_kmh",2)} km/h였다.</p>'
notback=lambda tab:' · '.join(tab.index[tab.recover_s.isna()].tolist()) or '없음'
wk=lambda tab:tab.first10_abs.idxmax()
ix=(b.first10_abs-a.first10_abs).idxmax()
iy=(b.first10_abs-a.first10_abs).idxmin()
page+=f'<p>초기 최대 고도 편차가 가장 큰 조건은 기존 {wk(a)} {a.first10_abs.max():.3f} m, 보정 후 {wk(b)} {b.first10_abs.max():.3f} m였다. 편차가 가장 크게 줄어든 조건은 {iy}({pair(iy,"first10_abs")} m), 가장 크게 늘어난 조건은 {ix}({pair(ix,"first10_abs")} m)였다.</p>'
if all(k in complete for k in ['X1','X2','X3','X4']):
    keys=groups['전진비 복합']
    e=a.loc[keys,'h_priority_rms'].mean()
    g=b.loc[keys,'h_priority_rms'].mean()
    page+=f'<p>복합 조건 4건에서는 10~25초 고도 오차 RMS의 평균이 {e:.3f} m에서 {g:.3f} m로 {100*(1-g/e):.1f}% 줄었다. 초기 최대 편차는 전진비 축 0.93인 X1과 X3에서 줄었고 1.07인 X2와 X4에서 커졌다. 이 결과는 초기 고도 하락과 고속 구간 고도 유지 성능을 구분해 평가할 필요가 있음을 보여 준다.</p>'
page+=f'<p>감속 전까지 ±0.20 m 복귀 기준 미충족 조건은 기존 {notback(a)}, 보정 후 {notback(b)}이다. 이 분석 기준은 비행 자동 검사와 별개다.</p>'
assert v.priority_s.max()<12 and v.brake_s.min()>25
page+=f'<p><b>공통 속도 우선 구간</b>　속도 우선 진입이 가장 늦게 기록된 시점은 {v.priority_s.max():.2f}초였다. 전체 비행이 속도 우선에 들어간 12~25초의 고도 오차 RMS 평균은 {meanpair("locked_rms")} m였다. 최대 쓰로틀 목표 오차는 {v.locked_cmd_pp.max():.6f}%p였다. 10~25초 비교에는 일부 비행의 전환 말기가 들어갈 수 있다.</p>'
page+=table(['조건군','12~25초 기존 RMS (m)','보정 RMS (m)','감소 / 전체','기존 DOB RMS','보정 DOB RMS'],[[group,fmt(a.loc[seq,'locked_rms'].mean(),4),fmt(b.loc[seq,'locked_rms'].mean(),4),str(int((b.loc[seq,'locked_rms']<a.loc[seq,'locked_rms']).sum()))+' / '+str(len(seq)),fmt(a.loc[seq,'locked_dob'].mean()),fmt(b.loc[seq,'locked_dob'].mean())] for group,seq in groups.items() if seq])
for group,keys in groups.items():
    if not keys:continue
    page+='<details'+(' open' if group=='전체' else '')+'><summary>'+group+' · '+str(len(keys))+'개 조건</summary>'
    rows=[]
    for q in agg[agg.group==group].itertuples():
        rows.append([q.label,q.unit,q.n,fmt(q.baseline,q.precision),fmt(q.feedback,q.precision),fmt(q.delta,q.precision,True),f'{q.lower} / {q.higher}'])
    page+=table(['항목','단위','쌍','기존','보정','평균 차이','감소 / 증가'],rows)+'</details>'
page+='<aside>기존과 보정 양쪽에 수치가 있는 조건에 동일한 가중치를 줬다. 차이는 보정 − 기존이다. 값이 작아지는 것이 반드시 성능 향상을 뜻하지는 않는다. 고도 편차의 부호가 음수이면 목표보다 낮은 상태다.</aside></section>'
page+='<section><h2>2 · 조건별 고도와 속도</h2>'
page+=table(['조건','기체 / 로터 / J (%)','초기 최대 편차 (m)','편차 변화 (m)','초기 RMS (m)','10~25초 RMS (m)','12~25초 RMS (m)','최고 km/h','검사'],[[casebutton(k),' / '.join(str(round(v*100)) for v in plan['conditions'][k]),pair(k,'first10_abs'),change(k,'first10_abs'),pair(k,'first10_rms'),pair(k,'h_priority_rms'),pair(k,'locked_rms'),pair(k,'peak_kmh',2),'통과' if b.loc[k,'passed'] else '미통과'] for k in complete])
page+='<aside>기체 항력면적과 로터 항력계수 및 추력계수 곡선의 전진비 축 배율을 표시했다. J 축만 바뀌면 추력계수는 Cₜ(J / Kⱼ)로 조회하며 동력계수 곡선은 유지된다. 조건 버튼으로 아래 그래프를 전환할 수 있다.</aside></section>'
page+='<section><h2>3 · 시간에 따른 고도, 속도, 피치, 쓰로틀</h2><nav>'+''.join(casebutton(k) for k in complete)+'</nav>'
page+='''<nav><button data-span="10">처음 10초</button><button data-span="25">처음 25초</button><button data-span="0">감속 및 인계까지</button>　<span style="color:#3e5c99">┄ 기존</span>　<b>━ 보정 적용</b></nav>
<p id="detail"></p><div class="scroll"><svg id="plot" role="img" aria-label="선택한 조건의 시계열 그래프" viewBox="0 0 1060 637"></svg></div>
<nav><label for="slider">경과 시간</label><input type="range" id="slider" min="0" step="1"></nav>
<output id="numbers"></output>
<aside>가로축은 Offboard 진입 후 경과 시간이다. 피치는 기체의 실제 자세각이다. 음수는 기수를 내리는 방향이다. 쓰로틀은 PX4 자세 목표에 기록된 정규화된 집단 추력 명령이다. 각 그래프는 시각 확인용으로 20 ms 간격으로 다시 표시한다. 각 비행의 Offboard 종료 시점까지만 선을 그린다.</aside></section>'''
page+='<section><h2>4 · 천이와 명령 변동</h2>'
page+=table(['조건','고도 복귀 (s)','85% 도달 (s)','속도 우선 (s)','피치 변동 (°)','피치 명령 변동 (°)','쓰로틀 변동 (%p)'],[[k]+[pair(k,p,3) for p in ['recover_s','target_s','priority_s','pitch_ripple','pitch_sp_ripple','u_ripple_pp']] for k in complete])
page+='''<aside>복귀 시간은 초기 10초 중 고도 절대 편차가 가장 클 때부터 ±0.20 m 이내를 1초 연속 유지하기 시작할 때까지다. 감속 시작 전까지 조건을 만족하지 못하면 대시로 표시한다. 최초 85% 도달 기준은 0.8499 이상이다. 속도 우선 진입은 양쪽 모두 약 1초 간격의 상태 로그를 사용한 근사값이다. 두 시각은 서로 다르다.</aside>
<aside>단기 변동은 처음 10초에 50 Hz로 맞춘 신호에서 21표본 중심 이동평균을 뺀 잔차 RMS다. 의도된 빠른 기동과 센서 노이즈도 포함되므로 기체 구조 진동의 측정치로 해석할 수 없다.</aside></section>'''
page+='<section><h2>5 · 보정량과 수직 외란 관측기</h2>'
page+=table(['조건','추력 보정 최대 (N)','전체 항력 배율 범위','감속 전 DOB RMS','10~25초 DOB RMS','동일 방향 (%)','업데이트 (%)'],[[k,fmt(x.adjust_peak_N,2),fmt(x.gain_min)+' ~ '+fmt(x.gain_max),pair(k,'dob_rms'),pair(k,'dob_steady_rms'),fmt(x.same_sign_pct,1),fmt(x.update_pct,1)] for k,x in b.iterrows()])
page+='''<aside>양쪽의 DOB 출력은 약 1 Hz 상태 로그에서 같은 방식으로 추출했다. 단위는 m/s²다. 나머지 열은 새 제어기 내부 기록이다. 업데이트율은 해당 제어 호출 사이에 8 ms 추정 갱신이 있었던 비율이다. 동일 방향은 수직 모델 변화와 DOB가 각각 0.05 m/s²를 넘고 부호가 같은 제어 표본의 비율이다. 부호만으로 중복 보상이라고 판정할 수 없다.</aside>'''
page+='<h3>같은 보정 비행에서 수직 가속도 잔차 비교</h3>'
page+=table(['조건','초기 공칭','초기 보정','초기 보정 + DOB','10~25초 공칭','10~25초 보정','10~25초 보정 + DOB'],[[k]+[fmt(x[phase+'_'+j+'_res']) for phase in ['early','fast'] for j in ['nominal','corrected','joint']] for k,x in b.iterrows()])
page+='''<aside>측정한 수직 속도 변화율에서 공칭 예측, 보정 예측, 보정 예측과 직전 DOB의 합을 각각 뺐다. 0.5초 구간별 시간 가중 평균을 구한 뒤 RMS로 표시했다. 단위는 m/s²다. 합산 후 값이 더 크면 지연이나 과보상 가능성을 확인해야 한다. 같은 비행 궤적에서 한 사후 계산이므로 DOB를 끈 비행 결과나 독립 센서 검증과는 다르다.</aside></section>'''
page+='<section><h2>6 · 감속, 정지와 Hold</h2>'
page+=table(['조건','감속 시작 (s)','정지 위치 (m)','전체 고도 최저 (m)','전체 고도 최고 (m)','종료 속도 (m/s)','인계','최대 rpm'],[[k,pair(k,'brake_s',2),pair(k,'stop_m',2),pair(k,'full_min'),pair(k,'full_max'),pair(k,'last_speed'),('정상' if x.normal_hold else '확인 필요'),fmt(x.rpm,0)] for k,x in b.iterrows()])
page+=f'<p>새 비행의 정상 인계는 {int(b.normal_hold.sum())}건, 최대 전진 거리는 {b.max_forward.max():,.2f} m다. 정지 위치는 Hold 전환 후 수평 속도 0.1 m/s 이하를 1초 이상 유지한 시점이다. 자동 검사에는 2 km 이내 정지, ±5 m 고도 범위, 인계 후 31초 Hold 관찰이 포함된다.</p>'
page+=f'<p class="caution">기존 회전수 경고 기준 16,667 rpm을 넘은 보정 비행은 {int((b.above_s>0).sum())}건이고 최대 {b.rpm.max():,.0f} rpm이다. 회전수 경고는 12개 자동 검사와 별개다. 시험은 시뮬레이션에 한정되며 실제 기체에서의 운용 적합성을 입증하지 않는다.</p>'
page+='<details><summary>검사 실패 및 감속 이유</summary>'+table(['조건','기존 감속 이유','보정 감속 이유','보정 미통과 항목'],[[k,str(a.loc[k,'brake_reason']),str(x.brake_reason),str(x.failures) if pd.notna(x.failures) else '없음'] for k,x in b.iterrows()])+'</details></section>'
page+='<section><h2>7 · 재현 및 검증 범위</h2>'
page+=f'<p>기존 항력 시험에서 조건별 기준 비행의 설정·모델·플러그인을 복제한 후 제어기와 관련 소스만 교체했다. 원본 바이너리와 YAML의 해시, 모델 동일성, 실행 중 로드된 모터와 스케줄러 라이브러리 경로를 확인했다. 채점 대상은 순차 실행에서 처음으로 통신·시각 오류 없이 완주한 비행이다. 비행 성능에 따른 검사 실패는 제외 사유가 아니다.</p>'
excluded=[e for e in trials if e['issue']]
page+=f'<p>병렬 준비 시험을 포함해 {len(trials)}회 시도 중 {len(excluded)}회는 통신·시각 또는 시작 문제로 별도 기록했다. 초기 병렬 실행에서는 20 ms 제어 표본 9개가 추정기 시간 범위를 벗어나는 문제도 확인했다. 순차 시험본은 제어기 설정을 유지하면서 제어 표본 사이에 직전 상태와 모터 응답으로 8 ms 추정 시계를 진행한다. 실제 센서의 신규 수신율을 높이는 기능은 없다.</p>'
page+='<details><summary>제외한 시도와 해시</summary>'+table(['조건','실행 폴더','동시 실행 수','제외 근거'],[[q['case'],q['run'],q['workers'],html.escape(q['issue'])[:130]] for q in excluded])
page+=f"""<p>기존 제어기 <code>{plan['baseline_hash']}</code><br>보정 적용 <code>{plan['new']['controller']}</code><br>공통 설정 <code>{plan['yaml']}</code></p></details></section>"""
page+='''<footer><a href="metrics.csv">비행별 측정값</a><a href="delta.csv">조건별 차이</a><a href="aggregate.csv">그룹별 집계</a><a href="traces.csv">시간 이력</a><a href="serial_plan.json">입력 기록</a><a href="runs.jsonl">시도 목록</a><a href="../README.md">설명서</a></footer></main><script>'''
data={}
for k in complete:
    data[k]=dict(info='기체 항력 · 로터 항력 · 전진비 축　'+' / '.join(str(round(f*100))+'%' for f in plan['conditions'][k])+'　　 초기 최대 편차 '+pair(k,'first10_abs')+' m')
    for name in ['baseline','feedback']:
        group=timelines[(timelines.case==k)&(timelines.variant==name)]
        data[k][name]=group[['time_s','h_m','kmh','pitch','collective']].iloc[::2].round(5).values.tolist()
page+='const data='+json.dumps(data,separators=(',',':'),allow_nan=False)+';'
page+="""
const el=id=>document.getElementById(id),chart=el('plot'),slider=el('slider'),numbers=el('numbers');
let which=data.X2?'X2':'REF',span=10,xScale,series;
const keys=[...document.querySelectorAll('button[data-key]')],spans=[...document.querySelectorAll('button[data-span]')];
const label=(x,y,s,anchor='end')=>'<text x="'+x+'" y="'+y+'" text-anchor="'+anchor+'">'+s+'</text>';
const titles=['고도 편차 (m)','수평속도 (km/h)','피치 (°)','쓰로틀 (%)'];
function draw(){
 keys.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.key===which)));
 spans.forEach(b=>b.setAttribute('aria-pressed',String(+b.dataset.span===span)));
 el('detail').textContent=which+'　'+data[which].info;
 series=['baseline','feedback'].map(k=>data[which][k].filter(r=>!span||r[0]<=span));
 const limit=span||Math.max(...series.map(s=>s.at(-1)[0]));
 xScale=t=>90+933*t/limit;
 const h=Math.max(.25,Math.ceil(4*Math.max(...series.flat().map(d=>Math.abs(d[1]))))/4);
 const limits=[[-h,h],[0,260],[-90,30],[0,1]];
 let n='';
 for(let j=0;j<4;j++){
    const [lo,hi]=limits[j],top=j*151+30,y=v=>top+(hi-v)*110/(hi-lo);
    n+=label(90,top-10,titles[j],'start');
    for(const z of [lo,(lo+hi)/2,hi]){
        n+='<path stroke="#d5e1e7" d="M90 '+y(z)+' H1023"/>'+label(78,y(z)+5,(j===3?100*z:z).toFixed(j===0?2:0));
    }
    for(let t=0;t<=limit;t+=span===10?1:5){
        n+='<path stroke="#e2ecf0" d="M'+xScale(t)+' '+top+' v110"/>';
        if(j===3)n+=label(xScale(t),625,t+'s','middle');
    }
    for(const index of [1,0]){
        n+='<path fill="none" stroke="'+(index?'#00866e':'#3e5c99')+'" stroke-width="'+(index?2.7:1.9)+'" '+(index?'':'stroke-dasharray="6 4"')+' d="M'+series[index].map(d=>xScale(d[0]).toFixed(2)+' '+y(d[j+1]).toFixed(2)).join(' L')+'"/>';
    }
 }
 chart.innerHTML=n+'<path id="cursor" stroke="#647886" stroke-dasharray="4 4"/>';
 slider.max=Math.max(...series.map(row=>row.length))-1;slider.value=Math.min(slider.max,150);show();
}
function show(){
 let i=+slider.value,t=i*.04;
 el('cursor').setAttribute('d','M'+xScale(t)+' 27 V600');
 let a=series[0][i],b=series[1][i];
 const v=(d,j)=>d?(d[j]*(j===4?100:1)).toFixed(j===1?3:2):'—';
 numbers.textContent=t.toFixed(2)+' s　'+titles.map((label,j)=>label+' '+v(a,j+1)+' → '+v(b,j+1)).join('　');
}
keys.forEach(b=>b.onclick=()=>{which=b.dataset.key;draw();if(b.closest('td'))el('detail').scrollIntoView({block:'center'})});
spans.forEach(b=>b.onclick=()=>{span=+b.dataset.span;draw()});slider.oninput=show;
chart.onpointermove=e=>{const x=chart.getBoundingClientRect();slider.value=Math.max(0,Math.min(slider.max,Math.round(((e.clientX-x.left)/x.width*1060-90)/933*slider.max)));show()};
draw();
</script></body></html>"""
(R/'report.html').write_text(page,encoding='utf8')
print(len(complete),'pairs',len(page),'chars',len(excluded),'excluded')
print(agg.query('group=="전체"')[['metric','n','baseline','feedback','delta','lower']].round(4).to_string(index=False))

