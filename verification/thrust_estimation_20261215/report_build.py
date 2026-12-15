"""Build an offline, dependency-free HTML report."""
import pandas as pd,numpy as np,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
def read(k):return pd.read_csv(HERE/'results'/(k+'.csv'))
metrics,score,stress,lag,trace,checks,extra,dob=[read(k) for k in ('metrics','scorecard','stress','lag','trace','checks','additional_nominal','dob_overlap')]
names={'REF':'기준','T01':'추력 70%','T02':'추력 80%','T03':'추력 90%','T05':'추력 110%','J01':'전진비 축 70%','J02':'전진비 축 80%','J03':'전진비 축 90%','J05':'전진비 축 110%','J06':'전진비 축 120%','J07':'전진비 축 130%'}
models={'LUT':'기존 LUT','A':'A 수직 잔차','B':'B 추력축 투영','C':'C 적응형','G':'C+ 작은 보정 억제'}
def table(h,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in h)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></div>'
active=metrics[metrics.phase=='active']
def pivot(f,val='mae'):return f.pivot(index='case',columns='model',values=val)
ma=pivot(active);pe=pivot(active,'peak')
def num(v):return f'{v:.2f}'
def compare(v):return [num(v[m]) for m in models]
p=score.set_index('method')
s='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>비행 로그에서 추력 추정 오차 비교</title>
<style>
*{box-sizing:border-box}body{margin:0;color:#142d43;background:#f1f5f8;font:15px/1.65 "Malgun Gothic",sans-serif;font-variant-numeric:tabular-nums}main{max-width:1160px;margin:auto;padding:30px 3vw}header{border-top:5px solid #087960;padding-top:14px}h1,h2,h3{letter-spacing:-.04em;line-height:1.35}h1{font-size:clamp(25px,3vw,37px);margin:.4em 0}h2{font-size:22px;margin:0 0 12px}h3{font-size:17px;margin:18px 0 6px}
small,aside,footer{font-size:13px;color:#4b6579}section,.card{background:white;border-radius:14px;border:1px solid #dce4ea}section{margin:16px 0;padding:22px}.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:10px}.card{padding:16px}.card b{font-size:25px;color:#076454;display:block}nav{display:flex;align-items:center;gap:10px;flex-wrap:wrap}button,select{font:inherit;color:#143e61;background:#f3f8fb;border:1px solid #b6cad8;padding:6px 9px;border-radius:7px;cursor:pointer}button:hover{background:#d9f1eb}a{color:#006a5a}.warn{background:#fff2dc;border-left:4px solid #d68f37;padding:14px;color:#663f0e}table{border-collapse:collapse;min-width:100%;white-space:nowrap;text-align:right;font-size:14px}th,td{padding:8px 9px;border-bottom:1px solid #e3ebf0}th:first-child,td:first-child{text-align:left}th{background:#e9f0f6;color:#36536c}td:last-child{color:#006857;font-weight:bold}.scroll{overflow:auto}svg{display:block;min-width:660px;width:100%;cursor:crosshair}svg text{font-size:13px;fill:#43647e}.flex{display:flex;gap:14px;flex-wrap:wrap;align-items:center}.green{color:#007862}.blue{color:#345db5}.orange{color:#ad510d}input{flex:1;min-width:100px}li{margin:7px 0}summary{font-weight:bold;cursor:pointer}code{font-size:13px}#numbers{font-size:14px;min-height:24px}.legend{margin:14px 0 3px}footer{padding:10px 0 20px}
</style></head><body><main>
<header><small>PX4_velocity　/　2026.12.15　/　기존 SITL 로그 재생　/　1~4단계</small><h1>추력 예측 오차를 비행 중에 추정할 수 있는가?</h1>
<p>기존 비행 경로에서 새로운 표본을 받을 때마다 과거 데이터로 추력을 추정했다. 실제 모터 회전수, 주입한 Kₜ·Kⱼ와 Gazebo 추력은 입력에서 제외했다. 추정값을 제어기에 전달하지 않았으며 새로운 비행은 수행하지 않았다.</p></header>
<div class="cards"><div class="card">불일치 10조건 평균 MAE<b>15.85 → 1.45 N</b>기존 LUT와 C+ 비교</div><div class="card">기준 조건 MAE<b>0.137 → 0.137 N</b>C+에서 기존 정확도 유지</div><div class="card">조건별 MAE 절반 이하<b>10 / 10</b>불일치 조건에서 C+ 적용</div><div class="card">최대 순간 오차<b>65.13 → 20.99 N</b>불일치 조건 전체 최댓값</div></div>
<p class="warn"><strong>판정　오프라인 후보 선정, 제어기 연동 보류</strong><br>추력 오차가 감소해도 기준 조건에서 항력 추정치를 20% 낮추면 C+의 평균 절대 오차가 11.46 N까지 증가했다. 항력 오차가 추력 오차로 섞일 수 있다. 고도 유지, Hold 방지, 폐루프 안정성 개선 여부는 검증하지 않았다.</p>
<section><h2>추정기별 결과</h2><p>기본 평가 구간은 Offboard 진입부터 회복 요청 직전까지다. 13조건 중 PX4 호버에 실패한 추력 120%와 130%는 해당 구간이 없다. 아래 평균은 각 조건에 같은 비중을 부여했다. 불일치 10조건은 전체 11조건에서 기준 조건을 제외했다.</p>'''
s+=table(['방법','기준 MAE (N)','불일치 MAE (N)','감소율','50% 이상 개선','최대 오차 (N)','전체 11조건 MAE (N)'],[[models[k],f'{r.nominal_mae:.3f}',num(r.mismatch_mean_mae),f'{r.mismatch_reduction:.1%}',f'{int(r.cases_below_half)}/10',num(r.worst_peak),num(r.average_all)] for k,r in p.iterrows()])
s+='''<p><b>A</b>는 수직 가속도 잔차를 추력으로 환산한다. 기체가 기울면 작은 수직 오차도 크게 증폭된다. <b>B</b>는 3축 잔차를 추력축에 투영한다. <b>C</b>는 같은 투영 잔차를 받아 정지 추력과 유입속도 관련 항의 가중치를 점진적으로 추정한다.</p>
<p><b>C+</b>는 처음 세 방법이 기준 MAE 1 N을 넘긴 결과를 보고 추가한 탐색적 변형이다. C가 제안한 보정 크기가 3 N 이하이면 기존 LUT를 유지하고 3~6 N에서는 보정 비율을 점진적으로 늘린다. 독립적인 최적값으로 검증한 문턱값은 아니다. C보다 작은 오차에 둔감하며 일부 조건의 응답이 느려진다.</p></section>
<section><h2>조건별 비교</h2><p>단위는 N이다. 조건을 선택하면 아래에서 시간에 따른 추력과 오차를 볼 수 있다.</p>'''
s+=table(['시험 조건','기존 MAE','A','B','C','C+','기존 최대','C+ 최대','C+ 감소율'],[[f'<button data-key="{k}">{v}</button>',*compare(ma.loc[k]),num(pe.loc[k,'LUT']),num(pe.loc[k,'G']),f"{1-ma.loc[k,'G']/ma.loc[k,'LUT']:.1%}"] for k,v in names.items()])
s+='''<p><small>기준 조건은 MAE와 최대 오차가 동일했다. 추력 70%에서는 처음 0.85초 만에 회복이 시작돼 보정 전의 초기 최대 오차가 크게 남았다.</small></p></section>
<section id="detail"><h2>기록된 추력과 예측값</h2><nav><select id="case" aria-label="시험 조건">'''+''.join(f'<option value="{k}">{v}</option>' for k,v in names.items())+'</select><select id="method" aria-label="방법">'+''.join(f'<option value="{k}">{v}</option>' for k,v in models.items() if k!='LUT')+'''</select>
<select id="segment" aria-label="보기"><option value="active">회복 요청 전</option><option value="first">처음 10초</option><option value="recovery">회복 구간</option><option value="all">Offboard 전체</option></select></nav>
<p class="legend"><b class="blue">━ Gazebo 모터 합</b>　　 <b class="orange">┄ 기존 LUT</b>　　 <b class="green">━ 선택 추정기</b></p>
<div class="scroll"><svg id="plot" viewBox="0 0 1000 440"></svg></div>
<div class="flex"><input type="range" id="cursor" aria-label="시각" min="0" step="1"><strong id="stamp"></strong></div><div id="numbers"></div><aside>그래프 위에서 마우스를 움직이거나 슬라이더를 조절하면 같은 시각의 값이 표시된다. 0초는 Offboard 진입 시점이다. 세로 점선은 속도 우선 진입과 회복 요청을 나타낸다. 시각은 로그 간에 약간 다를 수 있다.</aside></section>
<section><h2>운동 상태에 따른 차이</h2>'''
phase={'transition':'천이 및 정착','priority':'속도 우선','rapid':'빠른 자세 변화','recovery':'회복','all':'Offboard 전체'}
s+=table(['구간','조건 수','기존 MAE','A','B','C','C+'],[[label,metrics[metrics.phase==k].case.nunique(),*compare(metrics[metrics.phase==k].groupby('model').mae.mean())] for k,label in phase.items()])
s+='''<p>천이 및 정착은 속도 우선 기록 전까지이며, 진입 기록이 없으면 회복 요청까지다. 빠른 자세 변화는 회복 요청 전 자세 변화율이 15°/s 이상인 실제 기록을 따로 집계했다. 회복 구간은 회복 요청부터 Hold 진입 직전까지다. 속도 우선 기록은 약 1 Hz로 시점과 표본 수에 제한이 있다.</p><h3>보정 응답 지연</h3>'''
ll=lag[lag.method!='LUT'].groupby('method').lag_s
s+=table(['방법','사건 수','중앙값 (초)','최대 (초)'],[[models[k],len(v),num(v.median()),num(v.max())] for k,v in ll])
s+='''<p><small>실제 추력과 LUT의 차이가 같은 방향으로 5 N 이상인 6개 연속 표본이 처음 나타난 뒤, 보정도 같은 방향으로 5 N 이상인 6개 연속 표본이 나타날 때까지의 시간이다. 보정이 이미 문턱을 넘었다면 0초로 본다. 시정수나 순수 센서 지연을 측정한 것이 아니다.</small></p></section>
<section><h2>모델과 센서 가정을 바꿨을 때</h2><p>기록된 기체 운동과 모터 정답은 고정했다. 추정기에 전달하는 측정값과 모델 가정만 변경했다. 특히 바람 항목은 추정기에 잘못된 바람을 넣은 경우이며 실제 풍동 시험이나 유풍 비행을 뜻하지 않는다.</p>'''
ts={'noise':'속도 잡음 σ 0.05 m/s · 3회 평균','v_delay_40ms':'속도 지연 40 ms','q_delay_40ms':'자세 지연 40 ms','motor_65ms':'모터 시정수 25 → 65 ms','drag_080':'항력 추정 80%','drag_120':'항력 추정 120%','wind_east_5':'동풍 성분 가정 +5 m/s (동쪽 양수)','wind_east_minus5':'동풍 성분 가정 −5 m/s (동쪽 양수)'}
stress['test']=stress.test.str.replace(r'noise_\d','noise',regex=True)
means=stress.groupby(['test','model']).mae.mean().unstack()
ref=stress[stress.case=='REF'].groupby(['test','model']).mae.mean().unstack()
s+=table(['변경 항목','전체 LUT','A','B','C','C+','기준 LUT','기준 C+'],[[v,*compare(means.loc[k]),num(ref.loc[k,'LUT']),num(ref.loc[k,'G'])] for k,v in ts.items()])
s+='''<p><b>보정의 한계</b>　직선 고속 비행에서 항력 일부는 추력축과 같은 방향에 놓인다. 추정기는 모델에서 빠진 항력을 추력 부족으로 해석할 수 있다. 작은 보정 억제만으로는 해결되지 않는다. 독립적인 공력 데이터와 속도·자세가 다양한 검증 데이터가 필요하다.</p>
<h3>기존 수직 DOB와 중복 가능성</h3><p>기존 DOB와 C+ 보정의 수직 환산 크기가 모두 0.3 m/s²를 초과한 진단 표본 168개에서 두 값의 부호가 모두 같았다. 일부 오차를 함께 설명할 가능성이 있다. 두 값을 더해서 적용하지 않았다. 보정된 모델로 DOB의 잔차를 다시 계산한 폐루프 결과는 아직 없다.</p></section>
'''
s+='''<section><h2>검증 기록</h2><ul>
<li>시험 폴더의 <code>node.cpp</code>를 기준으로 PX4가 기록한 위치 추정 속도, 자세, 추력 명령만 사용했다. 원시 IMU 가속도는 이 노드가 직접 구독하지 않았다. 실제 모터 회전수나 전진비는 쓰지 않았다. 모델 질량은 기존 설정 5 kg이다.</li>
<li>속도는 8 ms, 자세는 4 ms, 기록된 추력 명령은 약 50 ms 간격이다. 명령은 다음 기록까지 유지하고 모터 응답 시정수 25 ms를 적용했다. 최근 8개 구간인 64 ms의 속도 차이와 힘 적분을 사용했다. 수신 지연은 ULog의 발행 시각만으로 재현할 수 없다.</li>
<li>현재 시점 출력 후에만 계수를 갱신했다. 11개 로그를 각각 17%, 51%, 89% 지점에서 잘라 다시 계산한 33회 모두 과거 출력 변화가 0 N이었다. 모터 정답은 추정 계산이 끝난 후 50 Hz로 대조했다. 추정값과 정답 사이 최대 시각 차이는 4 ms였다.</li>
<li>정답 시각을 ±20 ms 이동했을 때 C+의 11조건 평균 MAE는 1.30~1.41 N이었다. 이번 기준 LUT MAE는 0.137 N이다. 이전 보고서는 자세 및 속도에 양방향 보간을 사용해 수치가 소폭 다르다.</li>
<li>별도 기준 비행 2건에서도 C+와 LUT의 MAE가 각각 0.169 N, 0.171 N으로 같았다. 두 기록은 같은 시뮬레이터의 기준 설정이다. 독립적인 실기나 새로운 오차 조건에 대한 검증은 남아 있다.</li>
<li>측정한 것은 이미 지나간 비행 경로의 같은 시각 추력 추정 오차다. 아직 입력하지 않은 쓰로틀이나 미래 자세에서의 추력 예측 성능은 이 결과로 보장할 수 없다.</li></ul>
<details><summary>데이터 다운로드</summary><p>'''
for k,v in {'scorecard':'판정표','metrics':'전체 지표 및 구간별 RMSE·최대 오차','stress':'강건성 시험','lag':'보정 지연','dob_overlap':'DOB 비교','trace':'50 Hz 시계열','checks':'인과성 검사','additional_nominal':'별도 기준 로그','alignment':'시각 정렬 민감도'}.items():
    s+=f'<a href="../results/{k}.csv">{v}</a>　 '
s+='''</p></details></section><footer>오프라인 분석 전용　/　기존 제어기·설정·동역학 모델 변경 없음　/　제어기 연동 및 실기 적용 미검증</footer></main>
<script>const flights='''
data={}
for k,z in trace.groupby('case'):
    rows=z[['t','actual_N','LUT','A','B','C','G']].round(4).values.tolist()
    data[k]=dict(rows=rows,recovery=int((z.phase!='recovery').sum()),priority=int((z.phase=='transition').sum()) if (z.phase=='priority').any() else None)
s+=json.dumps(data,separators=(',',':'),allow_nan=False)+';\n'
s+='''
const $=id=>document.getElementById(id),sel=$('case'),meth=$('method'),phase=$('segment'),plot=$('plot'),slider=$('cursor');
let rows,j,X;
function show(){
 let i=Number(slider.value),r=rows[i];$('stamp').textContent=r[0].toFixed(2)+'초';
 $('numbers').textContent='모터 합 '+r[1].toFixed(2)+' N　 ·　 기존 '+r[2].toFixed(2)+' N　 ·　 선택 '+r[j].toFixed(2)+' N　 ·　 선택 오차 '+(r[j]-r[1]).toFixed(2)+' N';
 $('guide').setAttribute('transform','translate('+X(r[0])+' 0)');
}
function draw(){
 const f=flights[sel.value];j=({A:3,B:4,C:5,G:6})[meth.value];
 rows=phase.value==='active'?f.rows.slice(0,f.recovery):phase.value==='first'?f.rows.filter(r=>r[0]<=10):phase.value==='recovery'?f.rows.slice(f.recovery):f.rows;
 const t0=rows[0][0],t1=rows[rows.length-1][0];X=t=>75+900*(t-t0)/Math.max(t1-t0,.001);
 let s='';const text=(x,y,v,a='start')=>s+='<text x="'+x+'" y="'+y+'" text-anchor="'+a+'">'+v+'</text>';
 const line=(x,y,x1,y1,col,pattern='')=>s+='<line x1="'+x+'" y1="'+y+'" x2="'+x1+'" y2="'+y1+'" stroke="'+col+'" stroke-dasharray="'+pattern+'"/>';
 let peak=0,err=0;
 for(const r of rows){peak=Math.max(peak,r[1],r[2],r[j]);err=Math.max(err,Math.abs(r[2]-r[1]),Math.abs(r[j]-r[1]))}
 function panel(top,height,lo,hi,error){
  let Y=v=>top+height*(hi-v)/(hi-lo);
  text(4,top-10,error?'오차 (N)':'추력 (N)');
  for(let i=0;i<=4;i++){let v=lo+(hi-lo)*i/4;line(75,Y(v),975,Y(v),v===0?'#9caeba':'#dde6ec');text(66,Y(v)+4,v.toFixed(1),'end')}
  for(const [n,color,dash] of [[1,'#345db5',''],[2,'#c46520','5 3'],[j,'#007862','']]){
    if(error&&n===1)continue;
    s+='<polyline stroke="'+color+'" fill="none" stroke-width="'+(n===1?3.7:1.9)+'" stroke-dasharray="'+dash+'" points="'+rows.map(r=>X(r[0]).toFixed(2)+','+Y(r[n]-(error?r[1]:0)).toFixed(2)).join(' ')+'"/>';
  }
 }
 const lim=Math.max(.5,Math.ceil(err*2)/2);
 panel(37,190,0,Math.ceil(peak/20)*20,false);panel(265,134,-lim,lim,true);
 for(let i=0;i<=6;i++){let v=t0+(t1-t0)*i/6;text(X(v),422,v.toFixed(2)+' s','middle')}
 for(const [i,label] of [[f.priority,'속도 우선'],[f.recovery,'회복']]){
   if(i==null)continue;let t=f.rows[i][0];if(t<=t0||t>=t1)continue;
   line(X(t),30,X(t),400,'#687c89','4 3');text(X(t),20,label,X(t)>920?'end':'middle')
 }
 plot.innerHTML=s+'<line id="guide" x1="0" x2="0" y1="32" y2="399" stroke="#283c54" opacity=".6"/>';
 slider.max=rows.length-1;slider.value=Math.floor((rows.length-1)*.75);show();
}
slider.oninput=show;sel.onchange=meth.onchange=phase.onchange=draw;
plot.onpointermove=e=>{let b=plot.getBoundingClientRect();slider.value=Math.max(0,Math.min(rows.length-1,Math.round(((e.clientX-b.left)*1000/b.width-75)/900*(rows.length-1))));show()};
document.querySelectorAll('[data-key]').forEach(b=>b.onclick=()=>{sel.value=b.dataset.key;phase.value='active';draw();$('detail').scrollIntoView()});
sel.value='J06';meth.value='G';draw();
</script></body></html>'''
(HERE/'report/index.html').write_text(s,encoding='utf-8')

