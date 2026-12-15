"""Offline report for the independent drag rollout set. Inputs are scored on the first valid flight per cell."""
from launch import HERE,ROOT,CASES,history,freeze,read,sha,SDF,render
from pathlib import Path
import json,re,html
import pandas as pd,numpy as np
freeze()
def csv(k):return pd.read_csv(HERE/(k+'.csv'))
def f(x,d=2):
    return '—' if pd.isna(x) else f'{x:,.{d}f}'
def pct(x):return f'{x:.0%}'
fl=csv('flights').set_index('case')
err=csv('errors');trace=csv('trace');acts=err.query('phase=="active"')
assert set(CASES)==set(fl.index)==set(acts.case) and len(fl)==13 and len(acts)==65
assert (fl.prefix_err<1.e-8).all()
assert (fl.body_actual-fl.kb).abs().max()<1.e-8 and (fl.rotor_min-fl.kr).abs().max()<1.e-8 and (fl.rotor_max-fl.kr).abs().max()<1.e-8
assert fl.ct_err.max()<1.e-9 and fl.cp_err.max()<1.e-9
assert fl.body_err_N.max()<1.e-6 and fl.power_err_W.max()<1.e-6
assert np.isfinite(trace.select_dtypes(include=np.number)).all().all()
for k,r in fl.iterrows():
    d=ROOT/'sitl/runs'/r.run
    assert (d/SDF).read_text()==render(k)
    assert all(sha(d/i)==v for i,v in read(d/'manifest.json')['files'].items())
    z=trace[(trace.case==k)&trace.active]
    for row in acts[acts.case==k].itertuples():
        assert len(z)==row.n and abs(row.mae-(z.truth_N-z[row.method]).abs().mean())<1.e-7
methods=['lut','original','common','rotor','joint']
names=['기존 LUT','기존 C+','전체 항력','로터만','두 배율']
lab=dict(zip(methods,names))
keys=list(CASES)
def label(k):
    b,r,j=CASES[k]
    return '기준' if k=='REF' else f'{b:.0%} / {r:.0%} / {j:.0%}'
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(v)+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def highlight(row):
    return [('<b>'+f(row[m],3)+'</b>' if row[m]-min(row)<.0005 else f(row[m],3)) for m in methods]
groups=[('항력 단독 · 기준 포함',keys[:9]),('항력 단독 · 기준 제외',keys[1:9]),('항력 + 전진비',keys[9:]),('전체',keys)]
matrix=acts.pivot(index='case',columns='method',values='mae')
agg=[]
for g,ks in groups:
    for m in methods:
        v=acts[(acts.case.isin(ks))&(acts.method==m)]
        agg.append(dict(group=g,method=m,cases=len(ks),mean_mae=v.mae.mean(),peak=v.peak.max(),worst_mae=v.mae.max(),
                        avg_rmse=v.rmse.mean(),mean_drag_mae=v.drag_mae.mean(),mean_drag_axial=v.drag_axial.mean()))
pd.DataFrame(agg).to_csv(HERE/'aggregate.csv',index=False,encoding='utf-8-sig')
def summary(col='mae'):
    return table(['조건','건수',*names],[[g,str(len(ks)),*highlight(acts[acts.case.isin(ks)].groupby('method')[col].mean())] for g,ks in groups])
def calc(ks,method):return matrix.loc[ks,method].mean()
def button(k):return f'<button data-key="{k}">{k}　{label(k)}</button>'
def reason(r):
    s=str(r.brake)
    if 'planned braking' in s:v='계획 감속'
    elif 'early height' in s:v='고도·수직속도 조기 회복'
    elif 'forward distance stopping budget' in s:v='정지 거리 예산에 따른 감속'
    elif 'budget' in s:v='회복 여유 부족'
    else:v=html.escape(s if s!='nan' else '감속 기록 없음')
    if r.handover:v+=' · 정상 인계'
    elif 'fault 5' in str(r['exit']):v+=' · 시간 초과'
    elif 'envelope' in str(r['exit']):v+=' · 한계 이탈'
    else:v+=' · 인계 미확인'
    return v
a=history()
header='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>독립 검증 · 동역학 모델의 항력 변화</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f0f4f6;color:#19364e;font:15px/1.7 "Malgun Gothic",sans-serif;font-variant-numeric:tabular-nums}main{max-width:1250px;margin:auto;padding:3vw}header{padding-top:14px;border-top:6px solid #07705e}h1,h2,h3{letter-spacing:-.035em;line-height:1.4}h1{font-size:clamp(25px,3.3vw,38px)}h2{font-size:22px;margin:0 0 10px}h3{font-size:17px;margin:16px 0 6px}
section,.card{background:#fff;border:1px solid #dce6ea;padding:21px 24px;border-radius:14px;margin:17px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px}.card{margin:0;padding:14px 19px}.card b{font-size:26px;display:block}
small,aside,footer{font-size:13px;color:#516b80}b,a{color:#006c58}.warn{background:#fff2d9;color:#744711;padding:13px 16px;border-left:4px solid #cb8531}.scroll{overflow:auto}table{min-width:100%;border-collapse:collapse;font-size:13px;white-space:nowrap;text-align:right}td,th{padding:8px 10px;border-bottom:1px solid #e1e9ed}th{color:#345473;background:#edf3f7}th:first-child,td:first-child{text-align:left}tr:hover{background:#f4f9f7}
button,select{font:inherit;color:#1e4461;background:#f5f9fb;border:1px solid #ccdae5;padding:5px 9px;border-radius:7px;cursor:pointer}button:hover{background:#d9f3e8}nav{display:flex;align-items:center;gap:9px;flex-wrap:wrap}input{min-width:100px;flex:1}svg{width:100%;min-width:660px;display:block;cursor:crosshair}svg text{font-size:13px;fill:#415f77}code{word-break:break-all;font-size:12px}details{margin:10px 0}summary{cursor:pointer;font-weight:700}#val{font-size:13px}p{margin:10px 0 15px}
</style></head><body><main><header><small>PX4 SITL + Gazebo　/　독립 비행 로그　/　T022 · AMAX 2826 KV700</small>
<h1>기체와 로터의 항력을 바꾸면 추력 추정이 얼마나 달라질까?</h1>
<p>각 조건에서 Gazebo에 적용되는 항력계수를 변경한 뒤 50 m 호버부터 새로 비행했다. 비행 제어는 모두 기존 2D LUT 제어기가 담당했다. 새로운 추정기들은 같은 로그를 재생해 비교했으며 비행에 명령을 보내지 않았다.</p></header>'''
page=header+'<div class="grid">'
for desc,value,sub in [('새 비행 조건',str(len(fl))+'건','항력 9건 + 복합 오차 4건'),('기존 비행 자동 검사',str(int(fl.auto.sum()))+' / 13','비행별 12개 항목 모두 통과'),('속도 우선 기록',str(int(fl.priority_s.notna().sum()))+' / 13','약 1 Hz 진단 로그'),('분석 표본',f'{len(trace):,}개','Offboard 구간 · 50 Hz')]:
    page+=f'<div class="card">{desc}<b>{value}</b><small>{sub}</small></div>'
page+='</div>'
page+=f'''<p class="warn">회전수 경고 기준 16,667 rpm을 넘긴 비행은 {int((fl.above_s>0).sum())}건이다. 최대 기록은 {fl.rpm.max():,.0f} rpm이다. 시뮬레이션의 경고 기준은 자동 검사와 별개다. 실기 안전성과 추정기 연동 후의 안정성은 확인하지 않았다.</p>'''
page+=f'''<section><h2>항력과 추력의 오차가 동시에 생긴 경우</h2>
<p>복합 4조건에서 기존 LUT의 평균 오차는 {calc(keys[9:],'lut'):.2f} N, 전체 항력 보정은 {calc(keys[9:],'common'):.2f} N이었다. 두 배율 방식은 X1·X2, 전체 항력 방식은 X3·X4에서 더 정확했다. 네 조건의 평균은 전체 항력 방식이 가장 낮았다.</p>
<p>항력만 바꾼 9조건에서는 기존 LUT가 {calc(keys[:9],'lut'):.2f} N, 전체 항력 보정이 {calc(keys[:9],'common'):.2f} N이었다. 추력 곡선이 정확할 때 단순히 추력축 잔차를 학습하는 기존 C+는 항력 오차를 추력 오차로 잘못 받아들여 {calc(keys[:9],'original'):.2f} N의 오차가 발생했다.</p>
<aside>전체 항력 보정은 다음 검증 후보로 적합하다. 개별 조건에서는 두 배율 방식이 더 정확했고 한 조건당 한 번의 유효 비행으로는 두 방법의 우열을 일반화하기 어렵다.</aside></section>'''
page+='''<section><h2>추력 추정 결과</h2><p>Offboard 진입부터 회복 요청 직전까지 추정기별 평균 절대 오차(MAE)를 구했다. 단위는 N이고 작을수록 좋다. 구간별 비행시간이 달라도 각 조건에 동일한 가중치를 줬다. 초록색은 행별 최솟값이다.</p>'''+summary()
page+='''<p>기존 LUT는 추력 보정이 없다. C+는 추력축 방향 힘의 잔차를 학습하고 작은 보정은 억제한다. 다른 세 방식은 C+에 입력하는 항력 모델을 다르게 보정한다. 전체 항력은 기체와 로터의 항력에 한 배율을 적용한다. 로터만 방식은 기체 항력을 고정하며 두 배율 방식은 각각의 항력 배율을 추정한다.</p>'''
page+='''<h3>항력 벡터 추정 오차</h3><p>기체와 네 로터가 실제로 받은 항력 벡터의 합과 추정 벡터의 차이를 크기로 환산했다. 단위는 N이다. 기존 LUT와 C+는 같은 명목 항력식을 사용한다.</p>'''+summary('drag_mae')+'</section>'
page+='''<section><h2>조건별 추력 오차</h2><p>비율 순서는 기체 항력 / 로터 항력 / 전진비 축이다. 기체 항력은 세 축의 CdA, 로터 항력은 네 로터의 항력계수에 비율을 곱했다. 복합 조건에서만 Cₜ 곡선의 전진비 축을 바꾸고 동력계수 Cₚ는 유지했다. 조건을 선택하면 시간 이력을 비교할 수 있다.</p>'''
page+=table(['조건','최고 km/h',*names],[[button(k),f(fl.loc[k,'max_kmh'],1),*highlight(matrix.loc[k])] for k in keys])+'</section>'
page+='''<section id="detail"><h2>비행별 추력과 운동 기록</h2><nav><select id="test" aria-label="비행 조건">'''+''.join(f'<option value="{k}">{k}　{label(k)}</option>' for k in keys)+'''</select><select id="method" aria-label="비교 방법">'''+''.join(f'<option value="{k}">{lab[k]}</option>' for k in methods[1:])+'''</select>
<select id="window" aria-label="시간 구간"><option value="active">회복 전</option><option value="start">처음 10초</option><option value="all">Offboard 전체</option><option value="recover">회복 중</option></select></nav>
<p><span style="color:#344ea8">━ 모터 추력 합</span>　<span style="color:#c15b09">┄ 기존 LUT</span>　<b>━ 선택 방식</b>　<span style="color:#666">┊ 회복 요청</span></p>
<div class="scroll"><svg viewBox="0 0 1000 595" id="plot"></svg></div><nav><input type="range" min="0" step="1" aria-label="시각" id="time"><strong id="clock"></strong></nav>
<p id="val"></p><aside>0초는 Offboard 진입 시점이다. 고도와 속도는 기존 제어기로 비행한 동일한 궤적이다. 위의 방법을 변경해도 기체 궤적은 바뀌지 않는다. 스크롤 막대를 움직이거나 그래프에 마우스를 올려 값을 확인할 수 있다.</aside></section>'''
page+='''<section><h2>기존 제어기의 비행 결과</h2><p>고도 편차는 진입 고도 기준이고 Hold 이후 31초 관찰을 포함한다. 정지 위치는 Hold 인계 후 수평속도 0.1 m/s 이하를 1초 유지한 최초 확인 지점이다. 빈 값은 기록에 없거나 해당 조건을 충족하지 못한 경우다.</p>'''
page+=table(['조건','자동 검사','0.85 도달 s','속도 우선 s','고도 편차 m','회복 요청 s','Hold 속도 m/s','정지 m','감속·인계'],[[k,'통과' if r.auto else '미통과',f(r.target_s),f(r.priority_s),f(r.min_h)+' ~ '+f(r.max_h),f(r.brake_s),f(r.hold_speed),f(r.stop_m,1),reason(r)] for k,r in fl.iterrows()])
page+='''<p><small>0.85 도달은 ULog에서 추력 명령이 0.8499 이상인 첫 순간이다. 속도 우선은 약 1 Hz 진단에서 표시된 첫 시점이다. 전환 시각과 상태 기록 사이에 지연이 있을 수 있다.</small></p></section>
<section><h2>해석 범위와 재현성</h2><ol>
<li>비행 전 시험 구성과 원본 제어기, 추정기 및 분석 모듈 해시를 고정했다. 비행마다 별도의 PID·통신 환경에서 루프백만 활성화했다. 실기와 통신하지 않았다.</li>
<li>속도, 자세, 추력 명령의 현재·과거 데이터로 추정했다. 실행별 계수 및 모터 정답은 입력하지 않았다. 비행별로 17%, 51%, 89%까지 잘라 재생해 과거 예측이 유지되는지 확인했다.</li>
<li>기체 항력은 실제 적용된 기체 좌표계 힘과 속도로 검증했다. 로터 항력은 기록된 힘과 상대속도의 내적으로, 추력과 부하 곡선은 모터별 계수로 대조했다. 채점하는 경우에만 모터와 공력 기록을 사용했다.</li>
<li>9개 기본 조건에서는 추력 곡선이 고정돼 기존 LUT 자체가 정확할 수 있다. 기존 추력 모델과 실제 추력 곡선이 불일치하는 경우의 비교는 4개 복합 조건으로 구분했다. 바람, 중량 및 배터리 전압 변화를 동시에 검증하지 않았다.</li>
<li>조건별 첫 유효 비행 1건이다. 같은 시뮬레이터에서 얻은 새 궤적에 대한 평가로, 통계적 재현성이나 실제 기체에서의 성능을 확정할 수 없다.</li></ol>'''
page+=f'<p>총 {len(a)}회 실행했다. 시작 시 첫 상태 피드백 전의 경고만 있었던 {sum("initial_issue" in x for x in a)}건은 비행 오류와 구분했다. 로터 항력 120%의 첫 시도에서는 비행 중 제어 주기가 128 ms로 늘어 50 ms 제한을 넘겼고, 이 실행을 제외하고 재시험했다. 원래 판정은 각 실행의 drag_result.json에 보관했다.</p>'
if (HERE/'extra_flights.csv').exists():
    x=csv('extra_flights')
    page+=f'<p>경고 재분류 전에 자동 재시도가 시작돼 유효 비행 {len(x)}건이 추가로 기록됐다. 첫 유효 비행을 주 결과로 유지했다. <a href="extra_flights.csv">추가 비행</a> · <a href="extra_errors.csv">추가 추정 오차</a></p>'
page+='<details><summary>조건별 계수 검증과 실행 기록</summary>'
page+=table(['조건','기체 배율','로터 최소','로터 최대','최고 rpm','경고 초과 s','자동 검사 미충족','실행 폴더'],[[k,f(r.body_actual,4),f(r.rotor_min,4),f(r.rotor_max,4),f(r.rpm,0),f(r.above_s),html.escape(str(r.failed)) if pd.notna(r.failed) else '없음',r.run] for k,r in fl.iterrows()])
page+=table(['실행','분류','사유'],[[x['folder'],'주 평가' if x['folder'] in fl.run.values else '별도 기록',html.escape(str(x['issue'] or ('시작 전 경고만 발생' if 'initial_issue' in x else '비행 기록 확보')))] for x in a])
page+='</details><p>'
for link,name in [('aggregate.csv','종합 통계'),('flights.csv','비행별 결과'),('errors.csv','모든 추정 지표'),('trace.csv','50 Hz 기록'),('plan.json','고정한 시험 구성')]:
    page+=f'<a href="{link}">{name}</a>　'
page+='</p></section></main>'
data={}
for k,z in trace.groupby('case'):
    data[k]=dict(stop=int(z.active.sum()),rows=z[['t','truth_N','lut','original','common','rotor','joint','height','speed_kmh','vup']].round(4).values.tolist())
page+='<script>const tests='+json.dumps(data,separators=(',',':'),allow_nan=False)+';\n'
page+='''
const get=id=>document.getElementById(id),test=get('test'),method=get('method'),win=get('window'),svg=get('plot'),slider=get('time');
let series,index,X;
function marker(){
 const r=series[Number(slider.value)];get('clock').textContent=r[0].toFixed(2)+' s';
 get('val').textContent='모터 합 '+r[1].toFixed(2)+' N　·　LUT '+r[2].toFixed(2)+' N　·　선택 '+r[index].toFixed(2)+' N　·　고도 편차 '+r[7].toFixed(2)+' m　·　수평속도 '+r[8].toFixed(1)+' km/h　·　상승속도 '+r[9].toFixed(2)+' m/s';
 get('cursor').setAttribute('transform','translate('+X(r[0])+' 0)');
}
function draw(){
 const v=tests[test.value],rows=v.rows;
 series=win.value==='active'?rows.slice(0,v.stop):win.value==='start'?rows.filter(r=>r[0]<=10):win.value==='recover'?rows.slice(v.stop):rows;
 if(series.length<2){win.value='all';series=rows}
 index=({original:3,common:4,rotor:5,joint:6})[method.value];
 const t0=series[0][0],t1=series[series.length-1][0];
 X=t=>76+894*(t-t0)/(t1-t0);
 let s='';
 const txt=(x,y,v,a='middle')=>s+='<text x="'+x+'" y="'+y+'" text-anchor="'+a+'">'+v+'</text>';
 const line=(x,y,a,b,col,dash='')=>s+='<line x1="'+x+'" y1="'+y+'" x2="'+a+'" y2="'+b+'" stroke="'+col+'" stroke-dasharray="'+dash+'"/>';
 function panel(top,h,title,cols){
  const values=series.flatMap(r=>cols.map(i=>r[i]));let lo=Math.min(0,...values),hi=Math.max(.01,...values);
  const unit=hi-lo<5?.1:hi-lo<30?1:10;
  lo=Math.floor(lo/unit)*unit;hi=Math.ceil(hi/unit)*unit;
  const Y=z=>top+h*(hi-z)/(hi-lo);
  txt(76,top-12,title,'start');
  for(let i=0;i<=4;i++){let z=lo+(hi-lo)*i/4;line(76,Y(z),970,Y(z),'#dde6ea');txt(65,Y(z)+4,z.toFixed(unit<1?2:1),'end')}
  if(lo<0)line(76,Y(0),970,Y(0),'#96abbe');
  for(let c of cols){
    let color=c===1?'#344ea8':c===2?'#c15b09':c===7?'#7550a7':c===8?'#365a81':'#007460';
    s+='<polyline fill="none" stroke-width="'+(c===1?3.3:1.8)+'" stroke-dasharray="'+(c===2?'6 3':'')+'" stroke="'+color+'" points="'+series.map(r=>X(r[0]).toFixed(2)+','+Y(r[c]).toFixed(2)).join(' ')+'"/>';
  }
  if(v.stop<rows.length){let b=rows[v.stop][0];if(b>t0&&b<t1)line(X(b),top,X(b),top+h,'#697b8d','4 4')}
 }
 panel(31,205,'네 모터 추력 합 (N)',[1,2,index]);panel(283,117,'고도 편차 (m)',[7]);panel(445,110,'수평속도 (km/h)',[8]);
 for(let i=0;i<7;i++){let t=t0+(t1-t0)*i/6;txt(X(t),578,t.toFixed(2)+' s')}
 svg.innerHTML=s+'<line id="cursor" x1="0" x2="0" y1="28" y2="555" stroke="#34495b" opacity=".55"/>';
 slider.max=series.length-1;slider.value=Math.floor(series.length*.65);marker()
}
test.onchange=method.onchange=win.onchange=draw;slider.oninput=marker;
svg.onpointermove=e=>{const b=svg.getBoundingClientRect();slider.value=Math.max(0,Math.min(series.length-1,Math.round(((e.clientX-b.left)*1000/b.width-76)/894*(series.length-1))));marker()};
document.querySelectorAll('[data-key]').forEach(b=>b.onclick=()=>{test.value=b.dataset.key;win.value='active';draw();get('detail').scrollIntoView()});
test.value='X2';method.value='common';draw();
</script></body></html>'''
(HERE/'report.html').write_text(page,encoding='utf-8')
print('Verified',len(fl),'cases,',len(trace),'samples, max drag verification residuals',fl.body_err_N.max(),fl.power_err_W.max())
print(pd.DataFrame(agg)[['group','method','mean_mae','worst_mae','mean_drag_mae']].round(3).to_string(index=False))

