"""Summarize numerical equivalence, reader timing and measured flight outcomes."""
from compare import *
from live import lock
ref=lock()
def get(k):return pd.read_csv(OUT/(k+'.csv'))
v=get('flights').set_index('case').loc[['OFF','REF','B80','X2','X3']]
s=v[v['mode']=='shadow']
r=get('replay')
t=get('live_trace')
assert len(r)==24 and len(s)==4 and set(t.case)==set(s.index)
assert (v.controller==ref['controller']).all() and (v.yaml==ref['yaml']).all()
assert (s.live_cpp_python_max<1.e-7).all() and (s.gap_count==0).all()
assert (s.coverage>.98).all() and (s.available_coverage>.98).all()
assert (r.filter(regex='^max_').max()<1.e-7).all()
assert v['count'].min()==12
assert (v['mode'].iloc[0]=='disabled')
def proof():
    src=(HERE/'shadow.cpp').read_text()
    assert not any(p in src for p in ('/fmu/in/','create_publisher','create_client','->publish(','create_service'))
    assert src.count('create_subscription<')==4
    profiles={}
    for k in ['OFF','REF']:
        d=RUNS/v.loc[k,'run']
        x,on,off=inputs(d,next(d.rglob('*.ulg')))
        grid=np.arange(0,min(v.loc['OFF','brake_s'],v.loc['REF','brake_s']),.02)
        profiles[k]=x.command[past(x.tu,grid)]
    z=profiles['REF']-profiles['OFF']
    pd.DataFrame(dict(time_s=grid,off=profiles['OFF'],shadow=profiles['REF'],delta=z)).to_csv(OUT/'command_comparison.csv',index=False)
    audits=dict(controller=ref['controller'],yaml=ref['yaml'],diagnostic_sha256=digest(BUILD/'shadow'),
        publisher_paths=0,subscriptions=4,by_mode=v['mode'].to_dict(),cases=v.run.to_dict(),
        baseline_command_delta_mae=float(abs(z).mean()),baseline_command_delta_max=float(abs(z).max()),
        repeated_on_separate_flights=True,receipt_clock='steady microseconds',
        reader_sources={p.name:digest(p) for p in [HERE/'shadow.cpp',HERE/'replay.cpp',HERE.parent/'aero_support25/controller/adaptive_force_estimator.hpp']})
    (OUT/'audit.json').write_text(json.dumps(audits,indent=2))
    return audits
audit=proof()
names={'OFF':'기준 · 진단 끔','REF':'기준 · Shadow','B80':'기체 항력 80%','X2':'복합 X2','X3':'복합 X3'}
def fmt(x,n=2):return '—' if pd.isna(x) else f'{x:,.{n}f}'
def table(head,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+str(a)+'</th>' for a in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(a)+'</td>' for a in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def btn(k):return f'<button data-key="{k}">{names[k]}</button>'
page='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Shadow 모드 검증 | PX4_velocity</title>
<style>*{box-sizing:border-box}body{background:#f1f5f8;color:#13334a;margin:0;font:15px/1.7 "Malgun Gothic",sans-serif;font-variant-numeric:tabular-nums}main{max-width:1170px;margin:auto;padding:3vw}header{padding-top:17px;border-top:6px solid #05705c}h1,h2,h3{letter-spacing:-.04em;line-height:1.4}h1{font-size:clamp(25px,3vw,38px)}h2{font-size:22px;margin:0 0 13px}h3{font-size:18px}section,.card{background:#fff;border-radius:14px;border:1px solid #dce5ec;padding:22px;margin:15px 0}aside,small,footer{color:#49667d;font-size:13px}b,a{color:#046951}p{margin:12px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(188px,1fr));gap:12px}.card{margin:0;padding:14px 19px}.card b{display:block;font-size:25px}.warn{background:#ffefd6;border-left:4px solid #c18230;padding:14px;color:#754716}table{border-collapse:collapse;min-width:100%;text-align:right;font-size:14px;white-space:nowrap}th,td{padding:8px;border-bottom:1px solid #e0e9ef}th{background:#e9f1f7;color:#385773}th:first-child,td:first-child{text-align:left}.scroll{overflow:auto}button,select{color:#164262;background:#f3f8fa;border:1px solid #cadee7;font:inherit;padding:5px 9px;border-radius:7px;cursor:pointer}button:hover{background:#dcf4ee}nav{display:flex;align-items:center;gap:10px;flex-wrap:wrap}input{min-width:110px;flex:1}svg{width:100%;min-width:660px;display:block;cursor:crosshair}svg text{font-size:14px;fill:#496379}summary{font-weight:700;cursor:pointer}code{font-size:12px;word-break:break-all}li{margin:6px 0}</style></head><body><main><header>
<small>PX4_velocity　/　AMAX 2D LUT　/　2026.12.15　/　소프트웨어 시험</small>
<h1>제어 출력을 유지한 실시간 추력 추정 검증</h1>
<p>전체 항력 배율과 C+ 추력 보정을 C++로 이식했다. 별도 ROS 2 프로세스가 자세·속도·상태·추력 명령을 구독하고 CSV에만 결과를 기록했다. 기존 제어기 실행 파일과 설정을 그대로 사용했다.</p></header><div class="grid">'''
cards=[('기존 로그 재생',f'{len(r)}건',f'{r.samples.sum():,} 표본'),('추력 최대 구현 차이',f'{r.max_thrust_N.max():.2e} N','동일 입력 C++ ↔ Python'),('비행 자동 검사',f'{v.flight_pass.sum()} / {len(v)}건','비행당 12개 항목'),('Shadow 진단 표본',f'{int(s.live_count.sum()):,}개','4개 비행 · 8 ms 주기')]
for a,b,c in cards:page+=f'<div class="card">{a}<b>{b}</b><small>{c}</small></div>'
page+='''</div><section><h2>1 · C++ 이식 및 기존 로그 재생</h2>
<p>각 로그에서 동일한 순서로 측정값을 입력해 출력 차이를 점검했다. 현재 측정값으로 얻은 오차는 다음 표본부터 추정에 반영한다. 회전수·모터 추력·실험 배율은 추정 입력에서 제외했다.</p>'''
page+=table(['로그군','건수','표본','최대 추력 차이 (N)','최대 항력 배율 차이','LUT MAE (N)','보정 MAE (N)'],[[('최초 강건성' if k=='initial' else '독립 항력 시험'),len(g),f'{g.samples.sum():,}',f'{g.max_thrust_N.max():.2e}',f'{g.max_gain.max():.2e}',fmt(g.lut_mae_N.mean(),3),fmt(g.common_mae_N.mean(),3)] for k,g in r.groupby('group')])
page+='''<aside>표본 수에는 입력 초기화 구간이 포함된다. 평균 절대 오차(MAE)는 Offboard 진입부터 회복 요청 전까지 조건별 평균을 동일 비중으로 집계했다. 구현 차이는 같은 데이터를 준 두 계산의 차이이며 MAE는 Gazebo 모터 추력 합과의 차이다.</aside></section>
<section><h2>2 · 진단 프로세스와 제어 경로 분리</h2>
<p>진단 프로세스는 PX4 출력 4개를 읽으며 제어기 입력 토픽에 발행하지 않는다. 시험마다 원래 실행 파일과 설정 파일의 SHA-256을 대조했다. 모니터가 제어기의 상태, PID, DOB 및 기존 추력 예측 함수 결과를 바꾸지 않는다.</p>'''
page+=f'''<p>기준 비행 두 건의 정지 위치 차이는 {abs(v.loc['REF','stop_m']-v.loc['OFF','stop_m']):.2f} m였다. Offboard 진입 시각을 맞춘 뒤 공통 감속 전 구간을 20 ms 간격으로 비교한 추력 명령의 평균 절대 차이는 {audit['baseline_command_delta_mae']:.5f}, 최대 차이는 {audit['baseline_command_delta_max']:.5f}였다. 두 궤적은 별도 비행이며 센서 표본과 운영체제 스케줄이 다르다.</p>
<details><summary>해시 및 검증 범위</summary><p>제어기 <code>{audit['controller']}</code><br>제어기 설정 <code>{audit['yaml']}</code><br>진단기 <code>{audit['diagnostic_sha256']}</code></p>
<p>동일한 바이너리와 출력 경로 격리를 확인했다. 두 비행에서 발행하는 모든 명령의 비트 단위 일치나 실행 부하의 영향이 전혀 없음을 보장하는 시험은 아니다.</p></details></section>'''
page+='''<section><h2>3 · 새 SITL 비행 결과</h2>'''
page+=table(['조건','검사','최고 km/h','고도 편차 m','최대 쓰로틀','속도 우선 s','회복 s','정지 위치 m','인계'],[[names[k],'통과' if a.flight_pass else '미통과',fmt(a.peak_kmh),fmt(a.h_min)+' ~ '+fmt(a.h_max),fmt(a.max_command,3),fmt(a.priority_s),fmt(a.brake_s),fmt(a.stop_m),'정상' if a.normal_handover else '확인 필요'] for k,a in v.iterrows()])
page+='''<p>기체 항력만 바꾼 비행에서는 80%로 설정했다. 복합 X2는 기체 항력 85%, 로터 항력 115%, 전진비 축 107%이고 X3은 각각 115%, 85%, 93%다. 모두 이전 실험의 조합을 재사용한 새 비행이다. 기체의 고도와 정지 거리는 기존 제어기 성능이다.</p>'''
page+=f'<p class="warn">회전수 경고 기준 16,667 rpm을 초과한 비행은 {(v.above_s>0).sum()}건이며 최대 회전수는 {v.rpm.max():,.0f} rpm이다. 이 결과는 실제 기체 안전이나 추정기를 연결한 뒤의 안정성을 입증하지 않는다.</p></section>'
page+='<section><h2>4 · 실시간 추력 추정 정확도</h2><p>같은 시점에 사용할 수 있는 LUT와 보정값을 Gazebo의 모터 4개 추력 합과 비교했다. 단위는 N이다. 감소율이 음수이면 보정 후 오차가 커진 경우다.</p>'
page+=table(['조건','LUT MAE','보정 MAE','감소율','보정 RMSE','최대 절대 오차','비교 구간 포함률'],[[names[k],fmt(a.available_lut_mae,3),fmt(a.available_mae,3),('변화 < 0.01%' if abs(1-a.available_mae/a.available_lut_mae)<.0001 else fmt(100*(1-a.available_mae/a.available_lut_mae),1)+'%'),fmt(a.available_rmse,3),fmt(a.available_peak,3),fmt(a.available_coverage*100,2)+'%'] for k,a in s.iterrows()])
page+='<aside>각 추정 시각에 타이머 지연과 연산 시간을 더해 출력 사용 가능 시각을 근사했다. 파일 기록 및 프로세스 간 전달 비용은 제외했다. 추정기에는 시뮬레이터 정답을 입력하지 않았다.</aside>'
page+='<h3>속도 우선 전환 전후의 추력 오차</h3><p>평균 편향은 추정값에서 모터 추력 합을 뺀 값이다. 양수는 추력을 크게 예측했음을 뜻한다. 전환 시각은 제어기 로그에서 speed_priority=1이 처음 나타난 시점으로 잡았다.</p>'
page+=table(['조건','전환 전 MAE (N)','전환 후 MAE (N)','전환 후 편향 (N)','감속 직전 5초 편향 (N)','최대 오차 시각 (s)'],[[names[k],fmt(a.pre_priority_mae,3),fmt(a.priority_mae,3),fmt(a.priority_bias,3),fmt(a.final_5s_bias,3),fmt(a.peak_time,2)] for k,a in s.iterrows()])
page+=f'<p>X2에서 감속 직전 5초간 평균 {s.loc["X2","final_5s_bias"]:+.2f} N의 편향이 남았다. 이 시험만으로 항력과 추력 중 어느 항목이 잔여 오차를 일으켰는지 구분하기 어렵다.</p>'
page+='<h3>진단 표본과 연산 시간</h3>'
page+=table(['조건','표본 수','누락','최대 추력 구현 차이 (N)','연산 p99 (μs)','타이머 지연 p99 (ms)','최대 지연 (ms)'],[[names[k],fmt(a.live_count,0),int(a.gap_count),f'{a.live_max_delta_N:.2e}',fmt(a.compute_p99_us,2),fmt(a.emit_p99_ms,2),fmt(a.emit_max_ms,2)] for k,a in s.iterrows()])
page+='<aside>누락은 8 ms 진단 시각 간격을 기준으로 한다. 같은 센서값을 여러 번 사용하는 경우도 있으며 지연된 계산은 뒤늦게 실행될 수 있다. 제어기 실행 시간과 별개다.</aside></section>'
page+='<section><h2>5 · 시간별 추력과 항력 배율</h2><nav>'+''.join(btn(k) for k in s.index)+'</nav>'
data={k:g[['t','actual_N','lut_N','live_N','gain']].round(5).values.tolist() for k,g in t.groupby('case')}
page+="""
<style>button[aria-pressed=true]{background:#0c6158;color:white}.key{display:flex;flex-wrap:wrap;gap:14px;margin-top:14px;font-weight:bold}output{display:block;padding:8px 0;font-size:14px;min-height:40px}</style>
<div class="key"><span style="color:#243b52">● Gazebo 추력</span><span style="color:#bc5614">● 기존 LUT</span><span style="color:#008478">● Shadow 추력</span><span style="color:#7644aa">● 전체 항력 배율</span></div>
<div class="scroll"><svg role="img" aria-label="시간별 추력 및 전체 항력 배율" viewBox="0 0 960 420" id="chart"></svg></div>
<nav><label for="when">Offboard 경과 시간</label><input type="range" id="when" min="0" value="0" step="1"></nav>
<output id="values"></output>
<aside>그래프는 감속 전까지 8 ms 진단 시각 기준으로 마지막 추정값을 표시한다. 위 표는 지연을 포함하므로 그래프 수치와 약간 다를 수 있다. 항력 배율은 모델의 전체 항력에 곱하는 추정값으로 기체와 로터의 개별 물리 계수를 뜻하지 않는다.</aside></section>
<footer>검증 자료　<a href="flights.csv">비행 요약</a>　<a href="replay.csv">로그 재생</a>　<a href="command_comparison.csv">기준 명령 비교</a>　<a href="live_trace.csv">추정 이력</a>　<a href="audit.json">무결성 기록</a>　<a href="../README.md">실행 안내</a></footer>
</main><script>
const series="""+json.dumps(data,separators=(',',':'))+""";
const svg=document.querySelector('#chart'),when=document.querySelector('#when'),out=document.querySelector('#values'),btns=[...document.querySelectorAll('button')];
const color=['','#243b52','#bc5614','#008478','#7644aa'];
let rows,X,Y;
const label=(x,y,a,anchor='end')=>'<text text-anchor="'+anchor+'" x="'+x+'" y="'+y+'">'+a+'</text>';
function select(k){
 btns.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.key===k)));
 rows=series[k];const last=rows.at(-1)[0],top=Math.ceil(Math.max(...rows.map(a=>Math.max(a[1],a[2],a[3])))/20)*20;
 const delta=Math.max(.1,Math.ceil(10*Math.max(...rows.map(a=>Math.abs(a[4]-1))))/10);
 X=t=>70+t*860/last;
 Y=(v,i)=>i===4?325-50*(v-1)/delta:230-205*v/top;
 let a='';
 for(const [i,ticks] of [[1,[0,.25*top,.5*top,.75*top,top]],[4,[1-delta,1,1+delta]]]){
  for(const n of ticks){
   let y=Y(n,i);a+='<path d="M70 '+y+' H930" stroke="#d4e0ea"/>'+label(60,y+5,n.toFixed(i===4?1:0));
  }
 }
 a+=label(70,16,'추력 (N)','start')+label(70,262,'항력 배율','start')+label(930,408,'초');
 for(let j=0;j<last-.8;j+=5)a+=label(X(j),408,j,'middle');
 for(let i=1;i<=4;i++)a+='<path fill="none" stroke="'+color[i]+'" stroke-width="'+(i===1?4:1.9)+'" '+(i===2?'stroke-dasharray="6 3"':'')+' d="M'+rows.map(r=>X(r[0]).toFixed(1)+' '+Y(r[i],i).toFixed(2)).join(' L')+'"/>';
 svg.innerHTML=a+'<g id="cursor"></g>';
 when.max=rows.length-1;when.value=Math.floor(rows.length*.5);show()
}
function show(){
 const r=rows[+when.value],x=X(r[0]);
 document.querySelector('#cursor').innerHTML='<path d="M'+x+' 24 V376" stroke="#668393" stroke-dasharray="3 3"/>'+r.slice(1).map((n,j)=>'<circle cx="'+x+'" cy="'+Y(n,j+1)+'" r="4" stroke="white" fill="'+color[j+1]+'"/>').join('');
 out.textContent=r[0].toFixed(2)+' s　　Gazebo '+r[1].toFixed(2)+' N　　LUT '+r[2].toFixed(2)+' N　　Shadow '+r[3].toFixed(2)+' N　　항력 배율 '+r[4].toFixed(3);
}
svg.onpointermove=e=>{let b=svg.getBoundingClientRect(),t=((e.clientX-b.left)/b.width*960-70)/860*rows.at(-1)[0];let j=rows.findIndex(r=>r[0]>=t);when.value=j<0?rows.length-1:j;show()};
btns.forEach(b=>b.onclick=()=>select(b.dataset.key));when.oninput=show;select('X2')
</script></body></html>"""
(OUT/'report.html').write_text(page,encoding='utf8')
print('compared commands',audit['baseline_command_delta_mae'],audit['baseline_command_delta_max'])
print(s[['live_count','available_lut_mae','available_mae','available_coverage','compute_p99_us','emit_p99_ms','emit_max_ms','live_max_delta_N']].to_string())
print('total',s.live_count.sum(),'rpm',v.rpm.max())

