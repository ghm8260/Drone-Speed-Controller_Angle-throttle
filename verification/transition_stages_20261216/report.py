"""Stage comparison and interactive traces. Local self-contained HTML."""
from aggregate import *
v=pd.read_csv(R/'metrics.csv')
a=pd.read_csv(R/'summary.csv')
t=pd.read_csv(R/'traces.csv')
audit=read(R/'audit.json')
low,high=audit['window']
assert v.run.nunique()==52 and len(a)==16
def fmt(x,d=3):
    if pd.isna(x):return '—'
    return f'{x:,.{d}f}'
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+str(h)+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(cell)+'</td>' for cell in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def btn(k):return f'<button data-key="{k}">{k}</button>'
def grid(group,cols):
    z=a[a.group==group].set_index('stage').loc[steps]
    return table(['평가 항목']+labels,[[title]+[str(x) if d<0 else fmt(x,d) for x in z[key]] for key,title,d in cols])
def pivot(col):return v.pivot(index='case',columns='variant',values=col).loc[cases,steps]
def comp(col,unit,precision=3):
    x=pivot(col)
    rows=[]
    for k,line in x.iterrows():
        change=line.S3-line.S0
        delta=f'{change:+.{precision}f}' if np.isfinite(change) else '—'
        rows.append([btn(k),' / '.join(str(round(a*100)) for a in groups[k])]+[fmt(q,precision) for q in line]+[delta])
    return table(['조건','기체 / 로터 / J (%)']+[s+' '+unit for s in steps]+['S3 − S0'],rows)
def headerCard(label,v,tip):
    return '<div class="stat">'+label+'<b>'+v+'</b><small>'+tip+'</small></div>'
def stageInfo(k):
    z=v[v.variant==k]
    return [k,len(z),int(z.passed.sum()),int(z.normal_hold.sum()),int(z.failsafe.sum()),fmt(z.max_forward.max(),2),fmt(z.last_speed.max()),fmt(z.last_h.abs().max()),fmt(z.rpm.max(),0)]
page="""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>PX4_velocity | 천이 제어 4단계 검증</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2f6;color:#173247;font:15px/1.7 'Malgun Gothic','Noto Sans KR',sans-serif;font-variant-numeric:tabular-nums}main{max-width:1250px;margin:auto;padding:25px 3vw 55px}h1,h2,h3{line-height:1.35;letter-spacing:-.04em}h1{font-size:clamp(24px,3vw,38px);margin:10px 0 15px}h2{font-size:22px;margin:0 0 14px}p{margin:9px 0}header,section{padding:24px;margin:15px 0;background:white;border:1px solid #d9e4ea;border-radius:14px}header{border-top:6px solid #0a7167}b,a,.dec{color:#006a58}.inc{color:#aa480b}small,aside,footer{color:#52697a;font-size:13px}aside{margin:10px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(211px,1fr));gap:12px}.stat{border-radius:12px;background:#fff;padding:14px 18px;border:1px solid #d9e4ea}.stat b{display:block;font-size:23px}.caution{padding:14px;border-left:4px solid #c18230;background:#ffefd9;color:#714718}.scroll{overflow:auto}table{border-collapse:collapse;min-width:100%;white-space:nowrap;font-size:14px}th,td{text-align:right;padding:7px 9px;border-bottom:1px solid #e2e9ee}th:first-child,td:first-child{text-align:left}th{background:#eef4f8}button{background:#f4f8fc;color:#21435e;font:inherit;cursor:pointer;border:1px solid #bed2e0;border-radius:6px;padding:4px 10px}button[aria-pressed=true]{background:#03675b;color:white}nav{display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin:10px 0}input{flex:1;min-width:120px}svg{width:100%;min-width:730px;display:block;cursor:crosshair}svg text{font-size:14px;fill:#415f73}summary{cursor:pointer;font-weight:bold}details{margin:15px 0}output{font-size:14px;display:block;min-height:32px;line-height:1.6}code{font-size:12px;word-break:break-all}.label{background:#e9f5ef;color:#115a4e;font-size:13px;display:inline-block;padding:4px 11px;border-radius:5px}footer a{display:inline-block;padding-right:12px}
</style></head><body><main><header><span class="label">SITL · 13개 시험 조건　/　2026.12.16　/　v261216</span>
<h1>천이 중 고도 손실과 가속 시간 비교</h1>
<p>실시간 추력 보정과 전체 항력 보정을 적용한 기존 13건을 기준으로 사용했다. 각 단계는 직전 단계의 변경을 포함한다. 4단계는 세 시험본과 기준 제어기를 동일한 조건에서 대조한 결과다.</p></header><div class="grid">"""
main=a[a.group=='all'].set_index('stage')
for label,col,d,unit,tip in [('초기 최대 절대 고도 편차','first10_abs',3,' m','13조건의 최대 편차 평균'),('초기 최악 조건','worst',3,' m','13조건 중 가장 큰 고도 편차'),('85% 최초 도달','target_s',2,' s','진입 후 평균 소요 시간'),('속도 우선 진입','priority_exact_s',2,' s','제어기 내부 시각 기준')]:
    page+=headerCard(label,fmt(main.loc['S0',col],d)+' → '+fmt(main.loc['S3',col],d)+unit,tip+' · S0 → S3')

page+='''</div>'''
s0,s1,s2,s3=[main.loc[k] for k in steps]
active=v.loc[(v.variant=='S3')&(v.constrained>0),'case'].tolist()
page+='<section><h2>천이 성능과 고속 구간의 차이</h2>'
page+=f'<p><b>가용 추력으로 피치를 제한한 S2</b>에서 첫 10초 최대 절대 편차의 평균은 {s2.first10_abs:.3f} m로, S0 대비 {(1-s2.first10_abs/s0.first10_abs)*100:.1f}% 감소했다. S1 대비 {int(s2.better_prior)}개 조건에서 편차가 감소했다. Gazebo 위치 기준으로도 S0 {s0.gt_abs:.3f} m에서 S2 {s2.gt_abs:.3f} m로 변했다.</p>'
page+=f'<p>S2에서 85% 첫 도달은 S0 대비 {s2.target_s-s0.target_s:+.2f}초, 1초 이상 유지하기 시작한 시점은 {s2.tgt_sust_s-s0.tgt_sust_s:+.2f}초 차이가 났다. {low}~{high}초 구간의 평균 고도 RMS는 S0 {s0.steady_rms:.3f} m, S2 {s2.steady_rms:.3f} m, S3 {s3.steady_rms:.3f} m였다.</p>'
page+=f'<p>S3의 추가 진행 제한이 작동한 조건은 {", ".join(active) or "없음"}이다. S2와 비교해 {int(s3.better_prior)}개 조건에서 초기 최대 편차가 감소했다. 추가 기능이 작동하지 않은 조건의 차이는 해당 기능의 효과로 해석할 수 없다.</p>'
page+='<h3>X2와 X4의 하강 구간</h3><p>진입 후 4.9~5.7초의 피치·쓰로틀·상승속도 평균과 첫 10초 동안의 최저·최고 편차다. 상승속도가 음수이면 하강 중이다.</p>'
rows=[]
for k in ['X2','X4']:
    for x in v[v.case==k].sort_values('variant').itertuples():
        rows.append([k,x.variant,fmt(x.pitch_sp_49,2),fmt(x.pitch_49,2),fmt(x.collective_49*100,2),fmt(x.vup_49),fmt(x.first10_min),fmt(x.first10_max)])
page+=table(['조건','단계','피치 명령 (°)','실제 피치 (°)','쓰로틀 (%)','상승속도 (m/s)','최저 편차 (m)','최고 편차 (m)'],rows)
page+='</section>'

page+='''<section><h2>시험 구성</h2>
<p><b>S0 · 기준</b>　실시간 추력·전체 항력 보정, 0.2초 후 상태 판정, 피치 진행률 100 / 50 / 0%.</p>
<p><b>S1 · 예측 확대</b>　예측 간격 40 ms를 유지하고 0.6초 동안 15개 시점의 최대 고도 및 수직속도 편차를 검사한다.</p>
<p><b>S2 · 가용 추력</b>　0.2초 뒤 쓰로틀과 모터 응답이 허용하는 평형 피치를 구해 기존 목표가 너무 깊이 숙여지지 않도록 제한한다. 자세 변화율과 천이 예측 검사는 유지한다.</p>
<p><b>S3 · 연속 조절</b>　다음 피치 명령까지 진행할 수 있는 비율을 이분 탐색한다. 현재 명령도 허용 범위를 넘을 것으로 예측하면 진행·유지·기수 회복 후보의 편차를 비교한다.</p>
<aside>모든 조건에서 쓰로틀 목표와 상한 85%, 변화율 30%p/s, 자세 변화율 25°/s, 명목 천이 시간 5초, 제어 게인과 수직 외란 관측기(DOB) 및 감속 절차를 유지했다. 고도 기준은 Offboard 진입 시점이다. 평균은 조건별 동일 가중치로 계산했다.</aside></section>'''
cols=[('check_pass','자동 검사 통과 건수',0),('normal_hold','정상 Hold 인계 건수',0),('first10_abs','초기 최대 절대 편차 평균 (m)',3),('worst','초기 최악 편차 (m)',3),('worst_case','최악 조건',-1),('first10_min','초기 최저 고도 편차 (m)',3),('first10_max','초기 최고 고도 편차 (m)',3),('first10_rms','초기 고도 RMS (m)',3),('first10_vz','초기 최대 절대 수직속도 (m/s)',3),('gt_abs','Gazebo 초기 최대 절대 편차 (m)',3),('gt_rms','Gazebo 초기 고도 RMS (m)',3),('recover_s','최대 편차 후 ±0.20 m 복귀 (s)',3),('settled','복귀 기준 충족 건수',0),('tr_finish','천이 진행률 100% (s)',3),('target_s','85% 최초 도달 (s)',3),('tgt_sust_s','85% 1초 유지 시작 (s)',3),('priority_exact_s','속도 우선 진입 (s)',3),('steady_rms',f'{low}~{high}초 고도 RMS (m)',3),('peak_kmh','최고 수평속도 (km/h)',3),('full_abs','감속·Hold 포함 최대 절대 편차 평균 (m)',3),('worst_all','감속·Hold 포함 최악 편차 (m)',3),('stop_m','정지 위치 (m)',2),('pitch_ripple','초기 실제 피치 단기 변동 RMS (°)',4),('pitch_sp_ripple','초기 피치 명령 단기 변동 RMS (°)',4),('u_ripple_pp','초기 쓰로틀 단기 변동 RMS (%p)',4),('dob10_rms','초기 수직 DOB 출력 RMS (m/s²)',3),('better_ref','S0 대비 초기 최대 편차 감소 건수',0),('better_prior','직전 단계 대비 초기 최대 편차 감소 건수',0)]
page+='<section><h2>단계별 성능</h2>'+grid('all',cols)
for group,text in [('drag','항력 단독·조합 및 기준 9건'),('mixed','전진비 복합 X1~X4'),('X2_X4','고도 하락이 증가했던 X2·X4')]:
    page+='<details><summary>'+text+'</summary>'+grid(group,cols)+'</details>'
page+='<aside>초기 비교는 최초 10초다. 복귀는 최대 편차 시점 이후 ±0.20 m를 1초 동안 유지하기 시작한 시점까지 측정한다. 복귀하지 않은 비행은 복귀 시간 평균에서 제외한다. ULog의 명령이 84.99% 이상이 된 첫 시점을 쓰로틀 도달로 정의한다. 속도 우선 진입은 내부 제어 주기에서 확인했다.</aside></section>'
page+='<section><h2>13조건별 최대 절대 고도 편차</h2>'+comp('first10_abs','m')
for col,label,unit,d in [('gt_abs','Gazebo 진입 대비 최대 절대 편차','m',3),('first10_rms','초기 고도 RMS','m',3),('target_s','85% 쓰로틀 도달','s',3),('recover_s','고도 복귀 시간','s',3),('priority_exact_s','속도 우선 진입','s',3),('steady_rms','속도 우선 고도 RMS','m',3),('peak_kmh','최고 수평속도','km/h',2),('stop_m','정지 위치','m',2)]:
    page+='<details><summary>'+label+'</summary>'+comp(col,unit,d)+'</details>'
page+='<aside>조건은 기체 항력면적, 로터 항력계수, 전진비 축 배율 순서다. 추력계수는 Cₜ(J / Kⱼ)로 조회했다. 버튼을 누르면 그래프의 시험 조건이 바뀐다.</aside></section>'
page+='<section><h2>비행 이력 비교</h2><nav>'+''.join(btn(k) for k in cases)+'</nav>'
page+='''<nav><button data-view="10">처음 10초</button><button data-view="3">천이 후반</button><button data-view="25">처음 25초</button><button data-view="0">감속과 인계까지</button></nav>
<nav id="legend"></nav><p id="desc"></p><nav><label for="range">비교 시각</label><input type="range" min="0" step="1" id="range"><output id="time"></output></nav>
<div class="scroll"><svg id="chart" viewBox="0 0 1100 845" aria-label="고도, 수직속도, 실제 피치, 피치 명령, 쓰로틀, 수평속도 선 그래프"></svg></div>
<aside>단계명 옆의 체크박스로 선을 선택할 수 있다. 가로축은 Offboard 진입 후 시간이다. 커서를 움직이거나 슬라이더를 선택하면 각 단계의 값이 그래프 오른쪽에 표시된다. 피치가 더 음수이면 기체가 더 숙여진 상태다. 구간 끝은 각 비행의 인계 시점이다.</aside></section>'''
page+='<section><h2>제어기 내부에서 실제로 작동한 기능</h2>'
z=v[v.variant!='S0']
rows=[]
for name in steps[1:]:
    f=z[z.variant==name]
    rows.append([name,len(f),int((f.cap_count>0).sum()),int((f.fractional_count>0).sum()),int((f.nose_up_count>0).sum()),int((f.constrained>0).sum()),fmt(f.cap_s.mean()),fmt(f.p99_us.max()/1000,3),fmt(f.max_us.max()/1000,3)])
page+=table(['단계','비행','피치 제한','중간 진행률','기수 회복 후보 선택','진행 제한','평균 피치 제한 (s)','최대 p99 (ms)','최대 시간 (ms)'],rows)
page+='<aside>기능별 횟수는 한 번이라도 작동한 비행 수다. 피치 제한은 가용 추력 조건에 따른 목표 변경이다. 중간 진행률은 기존 0, 50, 100% 이외의 양수 선택이다. 진행 제한은 시계열 예측에서 100%보다 작은 단계를 택한 경우다. 계산 시간은 천이 후보 평가에 사용한 호스트의 경과 시간으로 전체 제어 주기 실행 시간과는 다르다.</aside>'
if z[z.variant=='S3'].constrained.sum()==0:
    page+='<p class="caution">S3에서 모든 제어 표본이 처음 제시한 후보를 채택했다. 이번 비행만으로 연속 진행률 탐색과 별도 기수 회복 기능의 추가 효과를 입증할 수 없다. S2와 S3의 결과 차이에는 독립 비행의 시각 차이와 센서 변동도 포함된다.</p>'
page+='<details><summary>각 조건의 후보 선택과 처리 시간</summary>'+table(['조건','단계','호출','피치 제한','진행 제한','중간 진행률','회복','최대 후보 수','p99 (ms)'],[[x.case,x.variant,int(x.plan_count),int(x.cap_count),int(x.constrained),int(x.fractional_count),int(x.nose_up_count),int(x.max_paths),fmt(x.p99_us/1000)] for x in z.itertuples()])+'</details></section>'
page+='<section><h2>감속 및 인계 결과</h2>'+table(['단계','유효 비행','검사 통과','정상 인계','Failsafe','최대 전진 (m)','최대 종료 속도 (m/s)','최대 종료 편차 (m)','최대 rpm'],[stageInfo(k) for k in steps])
page+=f'<p>새로 실행한 {len(z)}개 비교 비행 중 {int((z.above_s>0).sum())}개에서 프로젝트 회전수 경고 기준 16,667 rpm을 넘었다. 자동 검사와 회전수 경고는 별개다. 이 검증은 격리된 시뮬레이션에 한정되며 실기 운용 안정성을 판단하는 근거로 사용할 수 없다.</p>'
page+=f'<p>총 {audit["new_trials"]}회 실행 중 {len(audit["excluded"])}건은 시작·통신·시각 오류로 따로 기록했다. 조건별 첫 유효 실행을 사용했고 비행 성능을 이유로 교체하지 않았다. 제외한 실행도 시스템 신뢰성을 판단할 때 고려해야 한다.</p>'
if audit['excluded']:
    import html
    if (R/'interruptions.csv').exists():
        interrupted=pd.read_csv(R/'interruptions.csv')
        if set(interrupted.run)=={z['run'] for z in audit['excluded']}:
            page+='<p>단계별 중단 횟수는 '+', '.join('S'+str(k)+' '+str(n)+'건' for k,n in interrupted.groupby('stage').size().items())+'이다. 진입 전 '+str((interrupted.phase=='before entry').sum())+'건, 진입 후 '+str((interrupted.phase!='before entry').sum())+'건으로 확인됐다. 제어 주기 초과와 피드백 지연의 근본 원인은 확인되지 않았다. 중단 시도 중 PX4 Failsafe 기록은 '+str(int(interrupted.failsafe.sum()))+'건이다.</p>'
    page+='<details><summary>비교에서 제외한 시도</summary>'+table(['단계','조건','기록 위치','사유'],[['S'+str(z['stage']),z['case'],z['run'],html.escape(z['issue'])[:92]] for z in audit['excluded']])+'</details>'
page+='<details><summary>검증 범위와 해시</summary><p>각 비행은 격리된 네트워크에서 수행했다. 자동 검사는 정상 진입, 거리 기준 감속, 2 km 안에 정지, ±5 m 고도, 인계 후 31초의 Hold 관찰 등을 포함한다. 단계마다 동일 조건에서 1회씩 유효 비행을 비교했으므로 미세한 차이를 유의한 개선으로 판단할 수 없다.</p><p>피치와 쓰로틀 변동은 50 Hz 신호의 21표본 중심 이동평균 잔차 RMS다. 의도된 기동도 포함된다. DOB는 약 1 Hz 제어기 상태 기록 기준이다. Gazebo 실제 높이는 진입 시뮬레이션 높이를 뺀 값이며 PX4 고도 편차는 진입 목표에 대한 값이다.</p>'
page+='<p>동일 YAML <code>'+audit['yaml']+'</code></p>'+''.join('<p>'+name+' <code>'+h+'</code></p>' for name,h in audit['controller'].items())+'</details></section>'
page+='''<footer><a href="summary.csv">그룹별 집계</a><a href="metrics.csv">비행 측정값</a><a href="changes.csv">단계별 차이</a><a href="traces.csv">시간 이력</a><a href="interruptions.csv">중단 기록</a><a href="interruptions.csv">중단 시도 상세</a><a href="audit.json">검증 기록</a><a href="../README.md">코드와 재현 방법</a></footer></main>
<script>'''
data={}
for k in cases:
    data[k]=[]
    for name in steps:
        h=t[(t['case']==k)&(t.variant==name)]
        data[k].append(h[['time_s','h_m','vup','pitch','pitch_sp','collective','kmh']].iloc[::2].round(5).values.tolist())
page+='const series='+json.dumps(data,separators=(',',':'),allow_nan=False)+';'
page+="""
const el=id=>document.getElementById(id),svg=el('chart'),slider=el('range'),legend=el('legend');
const names=['S0 기준','S1 예측 확대','S2 가용 추력','S3 연속 조절'];
const colors=['#405774','#bd5b10','#6946bd','#007a62'];
const metrics=['고도 편차 (m)','수직속도 (m/s)','기체 피치 (°)','피치 명령 (°)','쓰로틀 (%)','수평속도 (km/h)'];
let key='X2',view=10,lo,hi,rows,X,Y;
legend.innerHTML=names.map((name,i)=>'<label style="color:'+colors[i]+'"><input style="min-width:0" type="checkbox" checked> '+name+'</label>').join('');
const toggles=[...legend.querySelectorAll('input')],keys=[...document.querySelectorAll('button[data-key]')],views=[...document.querySelectorAll('button[data-view]')];
function txt(x,y,s,anchor='end',c='#415f73'){return '<text style="fill:'+c+'" x="'+x+'" y="'+y+'" text-anchor="'+anchor+'">'+s+'</text>'}
function render(reset=true){
 keys.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.key===key)));
 views.forEach(b=>b.setAttribute('aria-pressed',String(Number(b.dataset.view)===view)));
 lo=view===3?3:0;
 hi=view===3?8:(view||Math.max(...series[key].map(a=>a.at(-1)[0])));
 rows=series[key].map(row=>row.filter(r=>r[0]>=lo&&r[0]<=hi));
 const all=rows.flat(),limits=[];
 for(let j=1;j<=6;j++){
    const values=all.map(d=>d[j]);
    const span=Math.max(...values)-Math.min(...values);
    let upper=Math.max(...values)+span*.09, lower=Math.min(...values)-span*.09;
    if(j===1||j===2){let lim=Math.ceil(10*Math.max(.1,upper,-lower))/10;lower=-lim;upper=lim}
    if(j===5){lower=0;upper=1}
    if(j===6)lower=0;
    limits.push([lower,upper]);
 }
 X=t=>80+(t-lo)*785/(hi-lo);
 Y=(i,v)=>i*135+122-92*(v-limits[i][0])/Math.max(.00001,limits[i][1]-limits[i][0]);
 let lines='';
 for(let j=0;j<6;j++){
   lines+=txt(80,j*135+20,metrics[j],'start');
   let [l,h]=limits[j];
   for(let u of [l,(l+h)/2,h]){
     lines+='<path stroke="#dce5ed" d="M80 '+Y(j,u)+' H865"/>'+txt(71,Y(j,u)+4,(j===4?100*u:u).toFixed(j<2?1:0));
   }
   for(let u=lo;u<=hi;u+=(hi<=10?1:5)){
     lines+='<path stroke="#e6edf3" d="M'+X(u)+' '+(j*135+30)+' v92"/>';
     if(j===5)lines+=txt(X(u),829,u+'s','middle');
   }
   for(let r of [3,2,1,0]){
     if(!toggles[r].checked)continue;
     let dash=['6 4','10 3','3 2','none'][r];
     lines+='<path fill="none" stroke="'+colors[r]+'" stroke-width="'+(r===3?3.1:1.9)+'" stroke-dasharray="'+dash+'" d="M'+rows[r].map(v=>X(v[0]).toFixed(1)+' '+Y(j,v[j+1]).toFixed(2)).join(' L')+'"/>';
   }
 }
 svg.innerHTML=lines+'<g id="cursor"></g>';slider.max=Math.max(...rows.map(r=>r.length))-1;
 if(reset)slider.value=Math.round((5.8-lo)/.04);show()
}
function show(){
 let i=+slider.value,time=lo+i*.04,x=X(time),s='<path d="M'+x+' 27 V800" stroke="#546e86" stroke-dasharray="3 3"/>';
 for(let j=0;j<6;j++)for(let r=0;r<4;r++){
   if(!toggles[r].checked)continue;
   const v=rows[r][i];
   if(v)s+='<circle cx="'+x+'" cy="'+Y(j,v[j+1])+'" fill="'+colors[r]+'" r="3.2" stroke="#fff"/>';
   s+=txt(897,j*135+46+r*23,'S'+r+'　　 '+(v?(v[j+1]*(j===4?100:1)).toFixed(j<2?3:2):'—'),'start',colors[r]);
 }
 el('cursor').innerHTML=s;el('time').textContent=time.toFixed(2)+' s';el('desc').textContent=key+'　·　'+lo+' ~ '+hi.toFixed(2)+' s';
}
keys.forEach(b=>b.onclick=()=>{key=b.dataset.key;render();if(b.closest('td'))legend.scrollIntoView({block:'center'})});
views.forEach(b=>b.onclick=()=>{view=Number(b.dataset.view);render()});
toggles.forEach(b=>b.onchange=()=>render(false));slider.oninput=show;
svg.onpointermove=e=>{const rect=svg.getBoundingClientRect();slider.value=Math.round(Math.max(0,Math.min(1,((e.clientX-rect.left)*1100/rect.width-80)/785))*slider.max);show()};render()
</script></body></html>"""
(R/'report.html').write_text(page,encoding='utf8')
print('Rendered',len(page),'chars')

