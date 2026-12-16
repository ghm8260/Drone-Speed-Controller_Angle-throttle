"""Generate a standalone Korean comparison, with side-by-side time histories."""
from launch import *
import pandas as pd,numpy as np,html
f=pd.read_csv(R/'metrics.csv')
t=pd.read_csv(R/'traces.csv')
m=pd.read_csv(R/'summary.csv').set_index('variant')
c=pd.read_csv(R/'checks.csv')
p=pd.read_csv(R/'pairs.csv').set_index('case')
z=pd.read_csv(R/'interruptions.csv')
audit=read(R/'plan.json')
A,B2=m.loc['v261215'],m.loc['S2']
keys=list(cases)
def num(x,n=3):
    return '—' if pd.isna(x) else f'{x:,.{n}f}'
def table(head,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+s+'</th>' for s in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(k)+'</td>' for k in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def button(k):return f'<button data-case="{k}">{k}</button>'
def card(key,value,label):return '<div class="stat">'+key+'<b>'+value+'</b><span>'+label+'</span></div>'
def ratio(a,b):return (1-b/a)*100
def pair(col,d=3):return ' → '.join(num(m.loc[v,col],d) for v in refs)
def reason(x):
    return {'early height/vertical-speed recovery':'고도·수직속도 조기 감속','planned braking distance reached':'계획 거리 감속','forward distance stopping budget':'잔여 거리 기준 감속'}.get(x,str(x) if pd.notna(x) else '미확인')
def state(x):
    if x.normal_hold:return '정상 Hold 인계'
    y=str(x.disabled)
    if 'fault 5' in y:return '시간 초과'
    if 'height/vertical-speed' in y:return '고도·수직속도 범위 이탈'
    return html.escape(y) if pd.notna(x.disabled) else '인계 미확인'
page="""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>PX4 SITL · v261215와 S2 비교</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#eef3f7;color:#182c3f;font:15px/1.65 'Malgun Gothic','Noto Sans KR',sans-serif;word-break:keep-all}
main{max-width:1190px;margin:auto;padding:22px 16px 45px}header{background:#102c45;color:white;padding:28px 30px;border-radius:16px}
h1{font-size:clamp(24px,4vw,34px);margin:6px 0}header p{margin:0;color:#ccdeeb}header small{letter-spacing:.12em;color:#89e1d7}h2{margin:0 0 14px;font-size:21px}h3{font-size:17px}
section,.stat{background:white;border:1px solid #dce5ed;border-radius:14px;padding:20px;margin-top:16px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(235px,1fr));gap:12px}.stat b{display:block;font-size:24px;color:#0c7068;font-variant-numeric:tabular-nums}
span,aside{font-size:13px;color:#51677c}aside{margin:12px 0 0;padding:12px 15px;background:#f3f7fa;border-radius:8px}
.scroll{overflow:auto}table{border-collapse:collapse;width:100%;font-size:14px;font-variant-numeric:tabular-nums;white-space:nowrap}th,td{padding:8px 11px;text-align:right;border-bottom:1px solid #e4edf4}th,td:first-child{text-align:left}th{background:#eaf1f6}th:not(:first-child){text-align:right}tr:nth-child(even){background:#f8fafc}
button,a{font:inherit;font-size:14px;cursor:pointer;padding:5px 11px;border-radius:7px;border:1px solid #c2d2df;color:#123d5a;background:white;text-decoration:none}
button:hover,button[aria-pressed=true]{background:#133d56;color:white}nav,footer{display:flex;flex-wrap:wrap;gap:6px;margin:12px 0}label{display:inline-flex;align-items:center;gap:5px}
#chart{display:block;width:100%;min-width:780px}#time{font-variant-numeric:tabular-nums;min-width:84px}input[type=range]{width:min(64%,600px)}code{overflow-wrap:anywhere;font-size:12px}summary{cursor:pointer;font-weight:bold;color:#204965;padding:10px 0}
.pass{color:#00736c}.fail{color:#b44224}p{margin:10px 0}
</style></head><body><main><header><small>PX4 / GAZEBO　·　AMAX 2826　·　APC 9×6E</small><h1>최초 제어기와 S2의 비행 비교</h1>
<p>v261215 (71ee410) → v261216 S2 (f3ec3e2)　·　13조건 × 2버전　·　50 m Hold에서 진입</p></header><div class="cards">"""
page+=card('자동 검사 전체 통과',pair('passed',0)+' / 13','비행당 12개 검사')
page+=card('초기 최대 절대 고도 편차',pair('first10_abs')+' m','진입 후 10초간 최대 편차의 조건 평균')
page+=card('정상 Hold 인계',pair('normal_hold',0)+' / 13','저속·수평 유지 후 인계 기록 기준')
page+=card('85% 쓰로틀 도달',pair('reached85',0)+' / 13','감속 전 84.99% 이상 명령')
page+='</div><section><h2>결과 해석</h2>'
page+=f'<p>초기 최대 절대 고도 편차가 13조건 중 <b>{int((p.first10_abs_change<0).sum())}개</b>에서 감소했다. 두 버전의 조건 평균 차이는 {A.first10_abs-B2.first10_abs:.3f} m이며 최초 버전 대비 감소율은 <b>{ratio(A.first10_abs,B2.first10_abs):.1f}%</b>다. Gazebo 실제 높이 기준 평균은 {pair("gt_abs")} m였다.</p>'
page+=f'<p>거리 기준 감속 시작은 {pair("planned",0)}건, 속도 우선 진입 기록은 {pair("priority",0)}건이다. 12~25초 전체가 속도 우선 구간인 경우만 고속 고도 RMS에 포함했다. 조기 감속으로 비행 길이가 달라진 조건에서 최고속도는 해당 비행에서 도달한 값이다.</p>'
page+=f'<aside>두 제어기의 기본 추력 모델과 실시간 보정 기능, 천이 제어가 함께 다르다. 이번 비교로 각 변경의 개별 기여도는 분리할 수 없다. 기존 S0 시험 결과는 사용하지 않았다. 13조건은 서로 다른 모델이며 동일 조건에서 반복 측정한 표본이 아니다.</aside></section>'
seven=pd.read_csv(R/'common7.csv').groupby('variant').peak.mean()
attempts=pd.read_csv(R/'attempts.csv')
page+='<section><h2>조기 감속과 재시험을 고려한 비교</h2>'
page+=f'<p>최초 버전은 5조건에서 첫 10초 이내에 감속했다. 최초 감속 기록은 진입 {f.active_end_s.min():.2f}초 후다. 모든 조건에 공통인 감속 전 첫 7초를 50 Hz로 비교해도 최대 절대 편차 평균은 <b>{seven.v261215:.3f} m → {seven.S2:.3f} m</b>로 {ratio(seven.v261215,seven.S2):.1f}% 감소했다.</p>'
page+=table(['기준','v261215 검사 통과','S2 검사 통과'],[[title]+[str(int(g[g.variant==v].passed.sum()))+' / '+str(len(g[g.variant==v])) for v in refs] for title,g in [('조건별 첫 시도',attempts.drop_duplicates(['case','variant'])),('중단 포함 전체 시도',attempts),('재시도 반영 조건별 비교',f)]])
page+='<p>S2 R80의 첫 시도는 감속 중 제어 주기가 81.6 ms로 길어져 제어기가 비활성화됐다. 원인은 확정하지 못했다. 동일 조건 재시도를 비교값으로 사용했다. 두 버전 모두 비교용 13건 전부에서 PX4가 Hold로 전환됐으나, 최초 버전 13건은 제어기의 정상 인계 기록이 없었다. 이 중 7건은 고도·수직속도 범위 이탈, 6건은 감속 시간 초과로 종료됐다.</p></section>'
page+='<section><h2>조건별 초기 고도 편차와 최고속도</h2>'
def flag(ok):return '<b class="pass">통과</b>' if ok else '<b class="fail">실패</b>'
page+=table(['조건','기체 / 로터 / J (%)','v261215 (m)','S2 (m)','편차 감소율','v261215 (km/h)','S2 (km/h)','기존 검사','S2 검사'],[[button(k),' / '.join(str(round(100*i)) for i in audit['conditions'][k]),num(x.first10_abs_original),num(x.first10_abs_s2),num(x.reduction_pct,1)+'%',num(x.peak_kmh_original,1),num(x.peak_kmh_s2,1),flag(x.passed_original),flag(x.passed_s2)] for k,x in p.iterrows()])
page+='<aside>기체 항력, 로터 항력, 전진비 축의 배율 순서로 표시했다. 초기 고도는 Offboard 진입 후 10초 동안 기준 고도에서 벗어난 거리를 절댓값으로 비교했다. 조건 버튼을 누르면 아래 그래프가 바뀐다.</aside></section>'
page+='<section id="charts"><h2>시간별 명령과 기체 응답</h2><nav>'+''.join(button(k) for k in keys)+'</nav>'
page+="""<nav><button data-end="10">초기 10초</button><button data-end="25">초기 25초</button><button data-end="0">Offboard 전체</button></nav>
<nav><label style="color:#b44d16"><input type="checkbox" id="old" checked>v261215</label><label style="color:#00796f"><input type="checkbox" id="new" checked>S2</label><b id="desc"></b></nav>
<nav><label for="range">진입 후 시간</label><input type="range" min="0" id="range" value="5" step=".02"><output id="time"></output></nav>
<div class="scroll"><svg id="chart" viewBox="0 0 1090 915" role="img" aria-label="고도와 수직속도, 피치 명령 및 실제 피치, 쓰로틀과 속도 비교"></svg></div>
<aside>오른쪽 값은 커서 시점이다. 피치가 음수이면 기수가 아래로 향하고 수직속도가 음수이면 하강한다. 각 곡선은 해당 버전의 Offboard 종료 시점에서 끝난다. 그림에 표시한 데이터는 약 25 Hz이며 지표 계산에는 원본 기록을 사용했다.</aside></section>"""
page+='<section><h2>13조건 통계</h2>'
cols=[('first10_abs','초기 최대 절대 고도 편차 평균 (m)'),('worst','초기 최악 조건의 편차 (m)'),('worst_case','초기 최악 조건'),('first10_rms','초기 고도 RMS (m)'),('first10_min','초기 최저 고도 편차 (m)'),('first10_max','초기 최고 고도 편차 (m)'),('first10_vz','초기 최대 절대 수직속도 (m/s)'),('gt_abs','Gazebo 초기 최대 절대 고도 편차 (m)'),('first10_active','감속 전 10초 확보 (건)'),('peak_initial_speed','첫 10초 최고 수평속도 (km/h)'),('target_s','85% 첫 도달 (s)'),('reached85','85%에 도달한 비행 (건)'),('sustained_s','85%를 1초 이상 유지하기 시작한 시각 (s)'),('sustained','85%를 1초 이상 유지한 비행 (건)'),('priority','속도 우선 진입 기록 (건)'),('steady_complete','12~25초 속도 우선 구간 확보 (건)'),('steady_rms','속도 우선 고도 RMS (m)'),('recover_s','초기 최대 편차 후 ±0.20 m 복귀 시간 (s)'),('recovered','감속 전 복귀한 비행 (건)'),('planned','거리 기준 감속 개시 (건)'),('normal_hold','정상 Hold 인계 (건)'),('peak_kmh','실제 도달 최고속도 평균 (km/h)'),('full_abs','감속과 Hold를 포함한 최대 절대 편차 평균 (m)'),('max_full','감속과 Hold를 포함한 최악 편차 (m)'),('max_distance','가장 긴 전진 거리 (m)'),('stopped_in_limit','2 km 이내 정지 확인 (건)'),('failsafe','PX4 Failsafe 발생 (건)'),('above_limit','Offboard 중 회전수 경고 기준 초과 (건)'),('max_rpm','최대 모터 회전수 (rpm)')]
page+=table(['지표','v261215','S2'],[[name]+[str(m.loc[v,key]) if key=='worst_case' else num(m.loc[v,key],0 if '(건)' in name or key=='max_rpm' else 3) for v in refs] for key,name in cols])
page+='<aside>시각은 진입 기준이다. 복귀는 첫 10초의 최대 편차 이후 ±0.20 m 안에서 1초 이상 유지하는 구간의 시작까지다. 도달 및 복귀 시간과 고속 구간 평균은 각 조건이 성립한 비행만 사용한다. — 표시는 해당 조건을 충족한 구간이 없다는 뜻이다.</aside></section>'
page+='<section><h2>감속과 인계</h2>'
page+=table(['조건','버전','감속 사유','감속 (s)','Offboard 종료 (s)','인계 결과','전진 최대 (m)','전체 편차 (m)','검사'],[[q.case,q.variant,reason(q.reason),num(q.brake_log_s,1),num(q.hold_s,1),state(q),num(q.max_forward,1),num(q.full_abs),str(q.checks_pass)+'/12'] for q in f.itertuples()])
page+='<aside>PX4가 Hold에 들어간 경우에도 제어기의 정상 저속·수평 인계 기록이 없으면 정상 인계로 집계하지 않았다. 시간 초과는 제어기 오류 코드 5를 뜻한다. 감속 사유와 시각은 제어기 로그, 비행 모드 시각은 ULog 기준이다.</aside>'
names=['진입 전 자세 출력 없음','자동 종료 시 Hold','저속·수평 후 정상 인계','거리 기준 감속','스위치 유지 시 재진입 없음','제어기 오류 및 RC 손실 없음','기준점 1회 캡처','2 km 이내 정지','전체 고도 편차 ±5 m','Hold 종료 고도·속도 안정','Hold 이외 명령 요청 없음','진입 시 쓰로틀 연속성']
expected=['ready_without_attitude_output','automatic_exit_is_hold','normal_braking_handover_logged','distance_braking_logged','held_on_does_not_reenter','no_fault_during_full_flight','one_reference_capture','stopped_inside_2000m','height_within_5m','stable_hold_height_speed','controller_only_requests_hold','bumpless_entry_collective']
assert set(c.name)==set(expected)
page+='<details open><summary>자동 검사별 통과 건수</summary>'+table(['검사','v261215','S2'],[[label]+[str(int(c.loc[(c.name==k)&(c.variant==v),'passed'].sum()))+'/13' for v in refs] for k,label in zip(expected,names)])+'</details></section>'
page+='<section><h2>시험 범위와 기록</h2>'
page+=f'<p>신규 실행은 {len(history())}회다. {len(z)}회 중단을 기록했고 각 조합에서 시각·통신 중단이 없었던 첫 비행을 채택했다. 성능 검사 실패는 결과에 포함했다. 조건별로 선행 버전을 바꿔 한 번에 한 기체만 실행했다. 별도 네트워크와 프로세스 공간에서 루프백으로만 통신했다.</p>'
if len(z):
    page+='<details><summary>중단 시도 상세</summary>'+table(['조건','버전','시도','중단 사유'],[[q.case,q.variant,q.run,html.escape(q.issue)] for q in z.itertuples()])+'</details>'
page+='<p>기존 PX4와 에이전트 실행 파일을 사용할 수 없어 저장된 버전으로 다시 빌드했다. PX4 런타임 패치, Gazebo 월드 패치, 해당 시험의 DDS 설정과 13개 기체 파일을 사용했다. 두 버전은 같은 새 PX4 실행 파일을 공유하며 이전 시험의 PX4 바이너리와 해시가 다르다.</p>'
page+='<p>프로젝트의 프로펠러 회전수 경고 기준 16,667 rpm은 자동 합격 기준에 포함되지 않는다. 이 결과는 소프트웨어 시뮬레이션에 한정된다.</p>'
page+='<details><summary>파일 검증 정보</summary>'+''.join('<p>'+name+'　<code>'+value+'</code></p>' for name,value in [('기존 제어기',refs['v261215']),('S2 제어기',refs['S2']),('PX4 소스',audit['px4_commit']),('PX4 실행 파일',audit['px4']),('이전 시험의 PX4',audit['original_px4']),('에이전트',audit['agent']),('공통 YAML',audit['yaml'])])+'</details></section>'
page+='<footer>'+''.join(f'<a href="{file}">{tag}</a>' for tag,file in [('종합 통계','summary.csv'),('전체 27회 시도','attempts.csv'),('공통 7초','common7.csv'),('13조건 비교','pairs.csv'),('26건 측정값','metrics.csv'),('자동 검사','checks.csv'),('시간 이력','traces.csv'),('중단 기록','interruptions.csv'),('해시 및 조건','plan.json')])+'</footer></main>'
data={}
for k in keys:
    data[k]=[]
    for v in refs:
        vals=t[(t['case']==k)&(t.variant==v)][['time_s','h_m','vup','pitch_sp','pitch','collective','kmh','gt_h_m']].iloc[::2].copy()
        vals['collective']*=100
        data[k].append(vals.round(5).values.tolist())
page+='<script>const series='+json.dumps(data,separators=(',',':'),allow_nan=False)+';'
page+="""
const byId=id=>document.getElementById(id);
const buttons=[...document.querySelectorAll('[data-case]')],windows=[...document.querySelectorAll('[data-end]')];
const fields=['','PX4 고도 편차 (m)','상승속도 (m/s)','피치 명령 (°)','실제 피치 (°)','쓰로틀 (%)','수평속도 (km/h)','Gazebo 높이 편차 (m)'];
const colors=['#bc501a','#087e72'],labels=['v261215','S2'];
let key='REF',end=10,maxT=10;
const chart=byId('chart'),slider=byId('range');
const left=88,right=894,width=right-left;
function path(x,y,u,v,c){return '<path stroke="'+c+'" stroke-width="1" d="M'+x+' '+y+' L'+u+' '+v+'"/>'}
function txt(x,y,s,c='#36546c',a='start',w=400){return '<text x="'+x+'" y="'+y+'" fill="'+c+'" text-anchor="'+a+'" font-size="13" font-weight="'+w+'">'+s+'</text>'}
function steer(){
 const t=Math.max(0,Math.min(maxT,+slider.value));
 byId('time').textContent=t.toFixed(2)+' s';
 const x=left+t/maxT*width;
 let out=path(x,18,x,882,'#627f94');
 for(let i=1;i<fields.length;i++){
    const y=24+(i-1)*127;
    series[key].forEach((s,v)=>{
       if(!byId(v?'new':'old').checked)return;
       const q=t>s[s.length-1][0]+.015?undefined:s[Math.min(s.length-1,Math.round(t/.04))];
       out+=txt(914,y+41+v*24,labels[v]+'   '+(q?q[i].toFixed(i<=2||i===7?3:2):'—'),colors[v],'start',650)
    })
 }
 byId('cursor').innerHTML=out;
}
function draw(){
 buttons.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.case===key)));
 windows.forEach(b=>b.setAttribute('aria-pressed',String(+b.dataset.end===end)));
 const pair=series[key];
 maxT=end||Math.ceil(Math.max(...pair.map(s=>s[s.length-1][0])));
 slider.max=maxT;slider.value=Math.min(+slider.value,maxT);
 byId('desc').textContent=key+'　·　진입 후 0~'+maxT+'초';
 let out='';
 const shown=pair.map(s=>s.filter(p=>p[0]<=maxT));
 for(let i=1;i<fields.length;i++){
   const top=24+(i-1)*127,bot=top+92;
   let vals=shown.flat().map(p=>p[i]);
   const low=Math.min(0,...vals),high=Math.max(0,...vals),pad=Math.max(.03,(high-low)*.08);
   const lo=low-pad,hi=high+pad;
   const y=value=>bot-(value-lo)/(hi-lo)*(bot-top),x=t=>left+t/maxT*width;
   out+=txt(left,top-7,fields[i],'#152c43','start',650);
   for(let n=0;n<=5;n++){
      out+=path(x(maxT*n/5),top,x(maxT*n/5),bot,'#e5ecf2');
      if(i===7)out+=txt(x(maxT*n/5),907,(maxT*n/5).toFixed(1)+' s','#485f70','middle')
   }
   for(let n=0;n<=2;n++){
      const v=low+n*(high-low)/2;
      out+=path(left,y(v),right,y(v),Math.abs(v)<1e-7?'#a6bccc':'#dfe9ef');
      out+=txt(left-10,y(v)+4,v.toFixed(i<=2||i===7?2:1),'#546e82','end')
   }
   shown.forEach((s,v)=>{
      if(!byId(v?'new':'old').checked)return;
      const d=s.map((p,n)=>(n?'L':'M')+x(p[0]).toFixed(2)+' '+y(p[i]).toFixed(2)).join('');
      out+='<path fill="none" stroke="'+colors[v]+'" stroke-width="1.8" d="'+d+'"/>'
   })
 }
 chart.innerHTML=out+'<g id="cursor"></g>';
 steer();
}
buttons.forEach(b=>b.onclick=()=>{key=b.dataset.case;draw();if(!b.closest('#charts'))byId('charts').scrollIntoView({block:'start'})});
windows.forEach(b=>b.onclick=()=>{end=+b.dataset.end;draw()});
byId('old').onchange=byId('new').onchange=draw;
slider.oninput=steer;
chart.onpointermove=e=>{const r=chart.getBoundingClientRect();slider.value=Math.max(0,Math.min(maxT,((e.clientX-r.left)*1090/r.width-left)/width*maxT));steer()};
draw();
</script></body></html>"""
(R/'report.html').write_text(page,encoding='utf-8')
for file in re.findall(r'href="([^"]+)"',page):assert (R/file).is_file()
assert len(data)==13 and all(len(d)==2 for d in data.values())
print('Verified HTML data and report links',len(page))
