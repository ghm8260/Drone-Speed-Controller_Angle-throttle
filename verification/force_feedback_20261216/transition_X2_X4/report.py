"""Interactive offline report generated from analyze.py outputs."""
from pathlib import Path
import pandas as pd, json,numpy as np
p=Path(__file__).resolve().parent
def load(k):return pd.read_csv(p/(k+'.csv'))
v=load('traces');e=load('events');w=load('windows');bal=load('balance')
assert len(e)==4 and len(v)==10004
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(value)+'</td>' for value in r)+'</tr>' for r in rows)+'</tbody></table></div>'
def pair(x,y,n=3):return f'{x:.{n}f} → {y:.{n}f}'
def get(k):return [e[(e.case==k)&(e.variant==variant)].iloc[0] for variant in ['baseline','feedback']]
page="""<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>X2 · X4 천이 고도 하락 분석</title><meta name="viewport" content="width=device-width,initial-scale=1">
<style>*{box-sizing:border-box}body{font:15px/1.75 'Malgun Gothic',sans-serif;background:#eef3f6;color:#173448;margin:0;font-variant-numeric:tabular-nums}main{max-width:1160px;margin:20px auto 60px;padding:0 3vw}section,header{background:white;padding:22px 25px;margin:15px 0;border-radius:14px;border:1px solid #d6e2ea}header{border-top:5px solid #007562}h1,h2,h3{line-height:1.4;margin:6px 0 12px;letter-spacing:-.04em}h1{font-size:clamp(24px,3vw,34px)}h2{font-size:21px}p{margin:10px 0}b,a,small{color:#006955}aside,footer{font-size:13px;color:#49667d}aside{margin:10px 0}.scroll{overflow:auto}table{border-collapse:collapse;min-width:100%;white-space:nowrap;font-size:14px}td,th{padding:7px 10px;border-bottom:1px solid #e3ecf1;text-align:right}th:first-child,td:first-child{text-align:left}th{background:#edf3f9}.warn{background:#fdf2db;color:#85531e;border-left:4px solid #aa701b;padding:12px}button{border-radius:6px;background:white;border:1px solid #b9cfdc;padding:5px 12px;font:inherit;cursor:pointer;color:inherit}button[aria-pressed=true]{background:#0b6359;color:white}nav{display:flex;gap:9px;align-items:center;flex-wrap:wrap}input{flex:1;min-width:100px}svg{min-width:730px;width:100%;display:block;cursor:crosshair}svg text{font-size:14px;fill:#48647a}#time{font-weight:bold;color:#0a6557}summary{cursor:pointer;font-weight:bold}details{margin:15px 0}footer a{margin-right:15px}.legend{margin:12px 0}.mark{background:#fff0d8;padding:3px 7px}code{font-size:12px}</style></head>
<body><main><header><small>PX4_velocity　/　폐루프 SITL　/　2026.12.16</small>
<h1>기수가 더 숙여진 동안 하강을 멈추기까지 걸린 시간</h1>
<p>X2의 최대 하락은 12.8 cm, X4는 9.4 cm 늘었다. 두 조건 모두 고도 최저점에 이르기 전 기체가 더 숙여져 위쪽으로 작용한 힘이 줄었다. X2에서는 쓰로틀 상승도 뒤처졌고, X4에서는 쓰로틀이 앞서 올라갔지만 하강이 더 오래 지속됐다.</p>
<p>시간은 Offboard 진입을 0초로 맞췄다. 표의 값은 <span style="color:#395fa4">기존</span> → <b>보정</b> 순서다. 피치가 더 음수이면 기수를 더 숙인 상태다. 고도와 수직속도는 위쪽을 양수로 표시한다.</p></header>
<section><h2>1 · 명령과 기체 반응</h2>"""
cols=[('피치 명령 최솟값 (°)','pitch_cmd_min'),('최대 기수 하강 명령 시점 (s)','t_cmd_min'),('실제 피치 최솟값 (°)','pitch_min'),('실제 피치 최솟값 시점 (s)','t_pitch_min'),('쓰로틀 상승률 4.15~5.50초 (%p/s)','slew'),('85% 최초 기록 (s)','t85'),('최저 수직속도 (m/s)','min_v'),('최대 하강 속도 시점 (s)','t_min_v'),('고도 최저점 시각 (s)','t_min'),('PX4 고도 최저 편차 (m)','h_min'),('Gazebo 진입 대비 최소 고도 (m)','gt_min'),('하강 후 수직속도 0 이상 (s)','zero_v'),('최저점부터 ±0.20 m 복귀까지 (s)','recover')]
page+=table(['지표','X2','X4'],[[label]+[pair(*(z[col] for z in get(k))) for k in ['X2','X4']] for label,col in cols])
page+='''<aside>85% 최초 기록은 명령 0.8499 이상부터다. 수직속도와 고도는 PX4에서 각각 추정하므로 최저점과 수직속도 영점 시점이 다를 수 있다. 복귀 기준은 감속 전 ±0.20 m 안에 1초 연속 머물기 시작한 시각이다.</aside></section>
<section><h2>2 · 피치와 쓰로틀 시간 이력</h2>
<nav><button data-key="X2">X2</button><button data-key="X4">X4</button>　<button data-view="detail">3.5~6.5초 확대</button><button data-view="full">처음 10초</button></nav>
<div class="legend"><strong style="color:#395fa4">┄ 기존</strong>　<b>━ 보정</b>　<span class="mark" id="mark"></span></div>
<nav><label for="slider">비교 시각</label><input id="slider" type="range" min="0" step="1"><output id="time"></output></nav>
<div class="scroll"><svg id="chart" viewBox="0 0 1000 810" aria-label="기존과 보정 시험의 경과 시간별 피치 명령, 실제 피치, 쓰로틀, 수직속도, 고도 및 상향 힘 비교"></svg></div>
<aside>그래프 위에서 마우스를 이동하거나 슬라이더로 시각을 선택하면 오른쪽 값이 갱신된다. 명령은 직전 기록값을 유지했다. 센서와 힘은 같은 시각으로 선형 보간했다. 마지막 그래프는 두 비행 간 상향 힘 차이다. 0 아래면 보정 비행에서 위로 작용한 힘이 더 작다.</aside></section>'''
for k in ['X2','X4']:
    a,b=[v[(v.case==k)&(v.variant==z)].set_index('t') for z in ['baseline','feedback']]
    page+=('<section><h2>3 · X2　피치 복귀와 쓰로틀 상승이 함께 뒤처짐</h2><p>4.9~5.7초 평균으로 피치 명령은 0.412°, 실제 피치는 0.399° 더 숙여졌고 쓰로틀은 0.592%p 낮았다. 총 상향 힘 차이는 −1.361 N이었다. 기수가 들리기 시작해도 실제 자세가 따라오는 데 시간이 걸렸다. 5.9초에 두 명령은 모두 85%였지만 기존 기체는 상승하고 보정 기체는 계속 하강했다.</p>' if k=='X2' else '<section><h2>4 · X4　85% 선도달 이후에도 남은 하강 속도</h2><p>3.5~4.5초부터 자세와 상향 힘 차이가 나타났다. 4.9~5.7초에는 쓰로틀이 평균 0.760%p 더 높아 상향 힘 차이를 거의 상쇄했지만 이미 하강 속도 차이가 있었다. 5.7~5.9초에는 추가로 기수를 0.306° 더 숙였고, 5.8초에는 두 명령이 모두 85%였다. 이때 총추력도 보정 쪽이 더 작았다.</p>')
    rows=[]
    for ti in [4.5,4.9,5.1,5.3,5.5,5.6,5.7,5.8,5.9,6.,6.1]:
        rows.append([f'{ti:.1f}']+[pair(a.loc[ti,c],b.loc[ti,c],n) for c,n in [('cmd_pitch',2),('pitch',2),('cmd_pct',2),('vup',3),('h',3),('support',2)]])
    page+=table(['초','피치 명령 (°)','실제 피치 (°)','쓰로틀 (%)','수직속도 (m/s)','고도 편차 (m)','상향 힘 (N)'],rows)
    page+='</section>'
page+='''<section><h2>5 · 상향 힘이 달라진 이유</h2>
<p>두 비행의 상향 힘 차이를 자세 변화, 모터 총추력 변화, 기체 및 로터 공력 변화로 나눴다. 모두 보정 − 기존이며 단위는 N이다. 양수는 보정 기체에서 위쪽으로 힘이 더 작용했음을 뜻한다. 총추력은 명령과 회전수, 속도 및 유입류가 함께 결정하므로 쓰로틀만의 효과로 해석하지 않는다.</p>'''
rows=[]
for k in ['X2','X4']:
    for t0,t1 in [(3.5,4.5),(4.5,4.9),(4.9,5.7),(5.7,5.9),(5.7,6.1),(6.1,6.5)]:
        r=w[(w.case==k)&(w.start==t0)&(w.end==t1)].iloc[0]
        rows.append([k,f'{t0:.1f}~{t1:.1f}']+[f'{r[c]:+.3f}' for c in ['cmd_pitch_diff','pitch_diff','cmd_pct_diff','attitude_part','thrust_part','aero_part','sum_delta']])
page+=table(['조건','구간 (s)','명령 Δ°','실제 Δ°','쓰로틀 Δ%p','자세 (N)','추력 크기 (N)','공력 (N)','합계 (N)'],rows)
page+='''<aside>상향 힘 = T·c + A. T는 네 모터 추력의 합, c는 추력축의 위쪽 방향 성분, A는 기체와 로터 공력의 상향 성분이다. Δ(T·c) = 평균 T × Δc + 평균 c × ΔT를 매 시각 계산했다. 자세 기여는 롤을 포함한다. 피치만 사용해도 X2의 4.9~5.7초와 X4의 5.7~5.9초에서 차이는 각각 0.01 N 이내다. 겹치는 구간을 합산하면 안 된다.</aside>
<h3>Gazebo의 실제 고도 차이와 교차 확인</h3>
<p>4.5초의 두 비행 간 고도·수직속도 차이에서 출발해 6.0초까지 힘 차이를 질량 5 kg으로 나누고 두 번 적분했다. 아래는 동일 시각에 비교한 고도 차이이며, 서로 다른 시각의 각 비행 최저점 차이와 구분해야 한다. 단위는 cm다.</p>'''
rows=[]
for _,r in bal[(bal.start==4.5)&(bal.end==6.)].iterrows():
    rows.append([r['case']]+[f'{100*r[c]:+.2f}' for c in ['offset','initial_v_effect','attitude_part','thrust_part','aero_part','predicted','groundtruth','error']])
page+=table(['조건','초기 고도','초기 수직속도 효과','자세','추력 크기','공력','계산 합계','Gazebo','차이'],rows)
page+='''<aside>적분 기여도는 시작 시각에 따라 달라진다. 3.5, 4.0, 4.5, 4.9초부터 각각 계산한 결과를 balance.csv에 보관했다.</aside></section>
<section><h2>6 · 제어기 해석과 한계</h2>
<p>4.15~5.50초 쓰로틀은 네 비행 모두 초당 약 30%p로 올라갔다. 설정된 상승률에 가까워 피치 명령에 따라 수직 추력이 줄어도 쓰로틀을 즉시 더 올릴 여유가 작았다. 목표는 85%이며 상한도 85%였다. 이미 하강 중이면 무게보다 큰 상향 힘이 발생해도 수직속도가 0이 되기까지 계속 고도가 낮아진다.</p>
<p>제어기는 예측 추력과 공력으로 목표 피치를 결정한 뒤 천이 진행률과 자세 변화율, 선행 예측을 이용해 최종 명령을 만든다. 추정 추력이 커지면 같은 수직 가속도에서 더 숙인 자세를 허용할 수 있다. 추력 예측 보정량은 모터에 직접 더한 힘이 아니다. X2에서 약 4.46초, X4에서 약 4.58초에 내부 추력 보정량 절댓값이 0.1 N을 넘었다. X4는 그 이전에도 자세 차이가 있어 추력 보정만으로 전부 설명하기 어렵다.</p>
<p>새 비행에서 천이 진행률은 X2 약 4.92~5.59초에 90.4%, X4 약 5.02~5.52초에 91.6%에서 정체됐다. 이때 하강 속도가 진행 조건 0.6 m/s를 넘었다. 진행률 정지 중에도 목표 피치와 쓰로틀은 계속 갱신됐다.</p>
<p class="warn">각 조건의 기존·보정 폐루프 비행 각 1건을 비교했다. 추력 보정과 항력 보정을 동시에 적용했기 때문에 각 알고리즘의 단독 인과 기여율은 확정할 수 없다. 실기 검증은 포함하지 않는다.</p>
<details><summary>시간 정렬 및 원본 기록</summary>
<p>시각 기준은 PX4 ULog의 vehicle_status가 Offboard로 전환된 첫 시점이다. 명령은 vehicle_attitude_setpoint, 피치는 vehicle_attitude, 고도 및 수직속도는 vehicle_local_position이다. Gazebo 교차 검증은 groundtruth와 모터 4개, 기체 항력 CSV를 사용했다. 고도 기준은 PX4 진입 목표와 Gazebo 진입 높이를 각각 사용한다. 원본 시각의 앞뒤로 표본을 보간하며 세부 표의 소수점은 기록 해상도를 높이지 않는다.</p>
<p>제어기 내부 feedback.csv와 ULog는 4.05~5.45초에 같은 쓰로틀 명령을 대응시켜 중앙값으로 맞췄다. 내부 기록 시간에 X2 약 52 ms, X4 약 78 ms를 더했다. 두 경우 모두 정렬 차이의 중앙절대편차는 약 5 ms였다. 이 값은 기체의 모터 지연 측정치가 아니다.</p>
</details></section>
<footer><a href="events.csv">주요 시점</a><a href="windows.csv">구간별 비교</a><a href="matched.csv">쓰로틀 최초 도달</a><a href="balance.csv">고도 적분</a><a href="traces.csv">시간 이력</a><a href="analyze.py">분석 코드</a><a href="../results/report.html">전체 13조건</a></footer></main><script>'''
cols=['t','cmd_pitch','pitch','cmd_pct','vup','h','sum_delta']
obj={}
for k in ['X2','X4']:
    obj[k]=[v[(v.case==k)&(v.variant==variant)][cols].fillna(0).iloc[::2].round(6).values.tolist() for variant in ['baseline','feedback']]
page+='const series='+json.dumps(obj,separators=(',',':'))+';'
page+="""
const chart=document.getElementById('chart'),slider=document.getElementById('slider'),time=document.getElementById('time'),mark=document.getElementById('mark');
const buttons=[...document.querySelectorAll('button')];
const names=['피치 명령 (°)','실제 피치 (°)','쓰로틀 (%)','수직속도 (m/s)','고도 편차 (m)','상향 힘 차이 (N)'];
const color=['#395fa4','#007562'];
const text=(x,y,z,a='end')=>'<text x="'+x+'" y="'+y+'" text-anchor="'+a+'">'+z+'</text>';
let k='X2',view='detail',pair,X,Y,lo,hi;
function draw(){
 buttons.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.key===k||b.dataset.view===view)));
 let detail=view==='detail';
 [lo,hi]=detail?[3.5,6.5]:[0,10];
 let [m,n]=k==='X2'?[4.9,5.7]:[5.7,5.9];
 mark.textContent='강조 구간　'+k+'　'+m+'~'+n+'초';
 pair=series[k].map(z=>z.filter(row=>row[0]>=lo&&row[0]<=hi));
 const limits=[detail?[-74,-50]:[-80,4],detail?[-74,-46]:[-80,4],detail?[20,90]:[0,90],[-1,.8],[-1,.4],[-4,4]];
 X=t=>72+(t-lo)/(hi-lo)*745;
 Y=(j,z)=>j*128+117-(z-limits[j][0])/(limits[j][1]-limits[j][0])*86;
 let html='';
 for(let j=0;j<6;j++){
    const y=128*j;
    html+=text(72,y+20,names[j],'start')+'<rect x="'+X(m)+'" y="'+(y+31)+'" width="'+(X(n)-X(m))+'" height="86" fill="#fff0d8"/>';
    for(let z of [limits[j][0],(limits[j][0]+limits[j][1])/2,limits[j][1]]){
       html+='<path d="M72 '+Y(j,z)+' H817" stroke="#dbe4ec"/>'+text(62,Y(j,z)+4,Number(z.toFixed(2)));
    }
    if(j===3||j===4)html+='<path d="M72 '+Y(j,0)+' H817" stroke="#8296aa"/>';
    for(let tick=lo;tick<=hi;tick+=detail ? .5 : 1){
       html+='<path stroke="#e2e9ed" d="M'+X(tick)+' '+(y+31)+' v86"/>';
       if(j===5)html+=text(X(tick),792,tick+' s','middle');
    }
    for(let r of j===5?[1]:[1,0]){
      const line=pair[r].map(row=>X(row[0]).toFixed(1)+' '+Y(j,row[j+1]).toFixed(2)).join(' L');
      html+='<path d="M'+line+'" stroke="'+(j===5?'#954d17':color[r])+'" stroke-width="'+(r?2.6:2)+'" '+(r?'':'stroke-dasharray="6 4"')+' fill="none"/>';
    }
 }
 chart.innerHTML=html+'<g id="cursor"></g>';
 slider.max=pair[0].length-1;slider.value=pair[0].findIndex(r=>r[0]>=(k==='X2'?5.3:5.8));show()
}
function show(){
 let i=+slider.value,t=pair[0][i][0],x=X(t);
 let html='<path d="M'+x+' 28 V757" stroke="#647484" stroke-dasharray="4 3"/>';
 for(let j=0;j<6;j++){
    for(let r of j===5?[1]:[0,1]){
        let val=pair[r][i][j+1],c=j===5?'#954d17':color[r];
        html+='<circle cx="'+x+'" cy="'+Y(j,val)+'" r="3.6" stroke="white" fill="'+c+'"/><text style="fill:'+c+'" x="838" y="'+(j*128+62+23*r)+'">'+(j===5?'차이':r?'보정':'기존')+'　'+val.toFixed(j<3?2:3)+'</text>';
    }
 }
 document.getElementById('cursor').innerHTML=html;
 time.textContent=t.toFixed(3)+' s';
}
buttons.forEach(b=>b.onclick=()=>{if(b.dataset.key)k=b.dataset.key;else view=b.dataset.view;draw()});
slider.oninput=show;chart.onpointermove=e=>{let r=chart.getBoundingClientRect();slider.value=Math.max(0,Math.min(slider.max,Math.round(((e.clientX-r.left)/r.width*1000-72)/745*slider.max)));show()};draw()
</script></body></html>"""
(p/'report.html').write_text(page,encoding='utf-8')
print('report',len(page),'chars')

