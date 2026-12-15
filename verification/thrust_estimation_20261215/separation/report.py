from pathlib import Path
import pandas as pd, numpy as np,json
home=Path(__file__).resolve().parent
def load(n):return pd.read_csv(home/(n+'.csv'))
methods={'original':'기존 C+','common':'전체 항력','rotor':'로터만','joint':'두 배율'}
labels={'REF':'기준','T01':'추력 70%','T02':'추력 80%','T03':'추력 90%','T05':'추력 110%','J01':'전진비 축 70%','J02':'전진비 축 80%','J03':'전진비 축 90%','J05':'전진비 축 110%','J06':'전진비 축 120%','J07':'전진비 축 130%'}
tests={'standard':'추가 오차 없음','drag_080':'전체 항력 80%','drag_120':'전체 항력 120%','body80':'기체 항력 80%','body120':'기체 항력 120%','rotor80':'로터 항력 80%','rotor120':'로터 항력 120%','wind_east_5':'동쪽 바람 가정 +5 m/s','wind_east_minus5':'동쪽 바람 가정 −5 m/s','noise':'속도 잡음 σ 0.05 m/s'}
m=load('split')
a=m[m.phase=='active'].copy()
ref=a[a.test=='standard'].copy()
a['test']=a.test.str.replace('noise_[123]','noise',regex=True)
s=a.groupby(['test','method'])[['mae_N','drag_N','drag_axial_N','peak_N']].mean().reset_index()
s.to_csv(home/'summary.csv',encoding='utf-8-sig',index=False)
series=load('trace');extra=load('split_trace');comp=load('components');chk=load('checks')
assert len(series)==len(extra)==19193 and series[['case','t']].equals(extra[['case','t']])
assert chk.prefix_N.max()<1e-9 and len(chk)==13
assert comp.max_min_singular.max()<1e-9 and comp.axial_equivalence_max_N.max()<1e-9
legacy=load('../results/metrics').query("phase=='active' and model=='G'").set_index('case').mae
assert (ref[ref.method=='original'].set_index('case').mae_N-legacy).abs().max()<1e-8
base=load('metrics').query("phase=='active'").set_index(['case','test'])
for k,col in [('original','orig_mae'),('common','new_mae')]:
    assert (m[(m.phase=='active')&(m.method==k)].set_index(['case','test']).mae_N-base[col]).abs().max()<1e-7
frame=series.join(extra[['rotor','joint']])
def table(head,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+h+'</th>' for h in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(c)+'</td>' for c in r)+'</tr>' for r in rows)+'</tbody></table></div>'
def compare(title,t,keys):
    t=t.reindex(index=list(keys),columns=list(methods))
    assert np.isfinite(t.values).all()
    return table([title]+list(methods.values()),[[keys[i]]+[f'<b>{v:.3f}</b>' if abs(v-r.min())<.0005 else f'{v:.3f}' for v in r] for i,r in t.iterrows()])
page='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>추력과 항력은 어디까지 구분할 수 있을까?</title><style>
*{box-sizing:border-box}body{background:#f0f4f7;color:#17344b;font:15px/1.65 "Malgun Gothic",sans-serif;margin:0;font-variant-numeric:tabular-nums}main{max-width:1120px;margin:auto;padding:3vw}header{border-top:5px solid #0c7463;padding-top:14px}h1,h2,h3{letter-spacing:-.04em}h1{font-size:clamp(24px,3.2vw,36px);line-height:1.3}h2{font-size:21px;margin-top:0}h3{font-size:16px}section,.card{background:white;border:1px solid #dde6ed;border-radius:14px;padding:22px;margin:15px 0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:9px}.card{padding:15px 18px;margin:0}.card strong{font-size:24px;color:#064f44;display:block}small,aside{color:#49647b;font-size:13px}b,a{color:#006857}select{font:inherit;background:#f5f8fc;color:#17344b;border:1px solid #cedde7;border-radius:7px;padding:6px 10px;margin:2px}.warn{background:#ffefd3;color:#724408;padding:14px;border-left:4px solid #c78533}.scroll{overflow:auto}table{border-collapse:collapse;min-width:100%;white-space:nowrap;text-align:right}th,td{font-size:14px;padding:7px 10px;border-bottom:1px solid #e0e7ed}th{color:#3d5871;background:#edf3f8}th:first-child,td:first-child{text-align:left}svg{width:100%;min-width:690px}svg text{fill:#456077;font-size:13px}.legend{font-size:14px}li{margin:7px 0}code{font-size:13px}summary{cursor:pointer;font-weight:bold}
</style></head><body><main><header><small>PX4_velocity　/　추력 추정기 검증　/　2026.12.15</small><h1>추력 오차와 항력 오차를 어디까지 구분할 수 있을까?</h1>
<p>추력축과 직각을 이루는 방향의 힘을 이용하면 항력 크기의 오차를 추정할 수 있다. 다만 추력축 방향의 힘만 달라진 상황에서는 추력과 항력의 변화량을 각각 확정할 수 없다.</p></header>
<div class="grid"><div class="card">추가 오차 없는 11조건<b></b><strong>1.33 → 0.64 N</strong>로터 항력만 보정</div><div class="card">전체 항력을 20% 작게 추정<strong>7.64 → 1.28 N</strong>전체 항력 배율 보정</div><div class="card">기체 항력을 20% 작게 추정<strong>6.34 vs 0.94 N</strong>로터만 보정 vs 전체 보정</div></div>
<p class="warn">모두 기존 궤적을 유지한 오프라인 추력 평균 절대 오차(MAE)다. 모델 오차의 원인을 미리 모르는 기체에 한 방식을 적용해도 안정적이라는 결론은 내릴 수 없다.</p>
<section><h2>무엇을 비교했나</h2>
<ul><li><strong>기존 C+</strong>는 이전 추력 추정기다. 추력 오차가 작을 때 보정을 억제한다.</li>
<li><strong>전체 항력</strong>은 추력축에 직각인 운동에서 기체와 로터 항력을 합한 힘의 배율 하나를 추정한다.</li>
<li><strong>로터만</strong>은 기체 항력 모델을 고정하고 로터 항력의 배율만 추정한다.</li>
<li><strong>두 배율</strong>은 과거 여러 시점의 운동을 묶어 기체와 로터의 항력 배율을 각각 추정한다. 운동 상태가 비슷하게 유지되면 두 값을 구별할 근거가 약해진다.</li></ul>
<p>세 변형 모두 추정한 항력을 반영한 뒤 같은 C+ 추력 추정식을 적용했다. 각 변형은 비행 시작 때 초기화했다. 실측 RPM과 비행별 추력 배율, Gazebo의 힘 로그는 추정기에 입력하지 않았다.</p></section>
<section><h2>추정기의 가정을 하나씩 바꾼 결과</h2><p>기존 경로와 채점용 정답은 유지하고, 추정기에 넣은 항력 모델과 바람 가정만 바꿨다. 속도 잡음은 별도로 3회 평균했다. 숫자는 11개 비행 조건을 동등하게 평균한 추력 MAE(N)다. 초록색은 행별 최솟값이다.</p>'''
page+=compare('변경한 가정',s.pivot(index='test',columns='method',values='mae_N'),tests)
page+='''<p><strong>선택에 영향을 주는 차이</strong>　로터만 보정하면 원래 로그에서 가장 낮은 오차를 얻지만, 기체 항력 가정이 틀렸을 때 성능이 크게 떨어진다. 시험한 가정들의 평균 MAE 중 최악의 값은 전체 항력 방식에서 약 1.99 N이었다. 이 수치는 시험 범위 밖의 오차 상한이 아니다.</p></section>
<section><h2>원래 항력 설정을 유지한 비행별 결과</h2>'''
page+=compare('조건 · MAE (N)',ref.pivot(index='case',columns='method',values='mae_N'),labels)
page+='''<p>전진비 축 120%에서 전체 항력 보정의 오차가 증가했다. 이 조건에서 실제 힘 로그로 대조한 추력축 방향 항력 오차가 1.30 N에서 2.23 N으로 증가했다. 전체 힘의 방향이 틀리면 배율 하나로 모든 방향을 맞추기 어렵다.</p></section>
<section><h2>비행 궤적에서 확인하기</h2><select id="flight" aria-label="비행 조건">'''+''.join(f'<option value="{k}">{v}</option>' for k,v in labels.items())+'''</select>
<select id="model" aria-label="항력 보정 방식"><option value="5">로터만</option><option value="4">전체 항력</option><option value="6">두 배율</option></select>
<select id="window" aria-label="구간"><option value="active">회복 요청 전</option><option value="first">처음 8초</option><option value="all">Offboard 전체</option></select>
<p class="legend"><span style="color:#354ca3">━ Gazebo 추력</span>　<span style="color:#b85812">┄ 기존 C+</span>　<b>━ 선택한 방식</b></p><div class="scroll"><svg id="plot" viewBox="0 0 1000 465"></svg></div>
<aside>위 그래프는 네 모터의 추력 합, 아래는 추력축에 직각인 명목 항력 성분이다. 아래 회색 띠는 신호가 3 N 이하인 구간을 읽기 위한 참고선이다. 기체의 비행 제한값이 아니다. 시간은 Offboard 진입 기준이다.</aside></section>
<section><h2>추력과 항력의 구분이 어려운 이유</h2>
<p>축 방향 단위벡터를 n, 추력을 T, 전체 공기력을 D로 쓰면 추진 및 공기력의 합은 <code>T n + D</code>다. 추력을 5 N 늘리고 공기력을 같은 축에서 5 N 줄여도 이 합은 같다. 실제 로그에서 이를 수치적으로 대조한 최대 차이는 3×10⁻¹⁴ N 미만이었다. 이는 구분할 수 없는 경우를 보여주는 수학적 예시다.</p>
<p>진입 후 처음 3초에서 추력축에 직각인 명목 항력은 평균 0.50 N이었다. 유입속도가 40 m/s 이상인 구간에서는 37.98 N이었다. 운동 변화가 작거나 직각 성분이 약하면 배율 추정이 센서 잡음에 민감해진다.</p>
<p>이 모델에서 기체와 로터의 항력 방향 및 추력축은 한 평면에 놓인다. 순간별 세 방향을 열로 배치한 행렬의 최소 특이값은 최대 4.4×10⁻¹⁶ 미만이었다. 따라서 한 시점만으로 세 힘의 크기를 모두 결정할 수 없다. 여러 시점을 묶어도 고정된 계수 가정과 충분히 다른 자세·유속이 필요하다.</p>
<h3>채점 전용 로그로 오차 원인 확인</h3><p>유입속도 40 m/s 이상이 관측된 8개 조건에서 기체 항력과 로터 항력을 각각 대조했다. 벡터 오차 크기의 조건별 평균은 기체 0.087 N, 로터 3.291 N이었다. 로터만 보정하는 방식이 기존 로그에서 유리했던 이유를 설명한다. 실제 기체의 항력 분포가 같다고 전제할 수 없다.</p>
<details><summary>항력 벡터 자체의 평균 오차 보기</summary><p>아래는 추력 MAE와 별도로, 기체 항력과 네 로터 항력을 더한 벡터의 오차 크기를 평가한 값이다. 단위는 N이다.</p>'''
page+=compare('가정',s.pivot(index='test',columns='method',values='drag_N'),tests)
page+='''</details></section>
<section><h2>검증 범위와 판단</h2>
<ul><li>기존 13개 조건 중 추력 120%·130%는 호버 실패로 제외했다. 본 평가 구간은 나머지 11개 조건의 Offboard 진입부터 회복 요청 전까지다. 초기 3초는 회복이 먼저 시작되면 그 시점까지만 포함했다.</li>
<li>기존 시험과 별도 기준 로그 2건을 각각 세 지점에서 잘라 총 39회 재생했다. 입력을 잘라도 과거 예측 오차의 변화는 10⁻⁸ N 미만이었다. 채점용 기체 항력 시각은 모터 기록 시각에 선형 보간했고, Gazebo 세계 좌표를 NED로 바꿨다.</li>
<li>전체 및 로터 방식은 0.55초, 두 배율 방식은 1.5초의 지수 가중치를 썼다. 배율 범위 0.5~1.5는 이번 분석에서 정한 가정이다. 정답을 보고 추가된 방식과 같은 로그를 반복 평가했으므로 독립 검증이 필요하다.</li>
<li>다음 검증에서는 기체와 로터의 실제 항력을 각각 바꾼 독립 시뮬레이션으로 비교해야 한다. 기존 DOB나 제어기와 연결하지 않았다. 고도, 자세, Hold 전환 개선은 확인하지 않았다.</li></ul>
<a href="summary.csv">가정별 결과</a> · <a href="split.csv">조건별 비교</a> · <a href="components.csv">항력 성분 대조</a> · <a href="split_extra.csv">별도 기준 시험</a> · <a href="../report/index.html">이전 추력 추정 보고서</a></section></main>
<script>const D='''+json.dumps({k:f[['t','truth_N','cross_N','old_N','new_N','rotor','joint']].round(4).values.tolist() for k,f in frame.groupby('case')},separators=(',',':'),allow_nan=False)+''';
const N='''+json.dumps(frame[frame.phase!='recovery'].groupby('case').size().to_dict())+''';
const el=id=>document.getElementById(id);
function plot(){
 const k=el('flight').value,w=el('window').value,m=+el('model').value,r=w==='all'?D[k]:w==='active'?D[k].slice(0,N[k]):D[k].filter(a=>a[0]<=8);
 const end=r[r.length-1][0],X=t=>75+900*t/end;let s='';
 const line=(x,y,xx,yy,c)=>s+='<line x1="'+x+'" y1="'+y+'" x2="'+xx+'" y2="'+yy+'" stroke="'+c+'"/>';
 const txt=(x,y,t,p='middle')=>s+='<text x="'+x+'" y="'+y+'" text-anchor="'+p+'">'+t+'</text>';
 function panel(top,h,ids,title){
 let ymax=Math.max(4,Math.ceil(Math.max(...r.map(a=>Math.max(...ids.map(i=>a[i]))))/4)*4);
 const Y=v=>top+h*(1-v/ymax);
 if(ids[0]===2)s+='<rect x="75" width="900" y="'+Y(3)+'" height="'+(Y(0)-Y(3))+'" fill="#e4eaed"/>';
 txt(75,top-12,title,'start');
 for(let j=0;j<=4;j++){const v=ymax*j/4;line(75,Y(v),975,Y(v),'#dce6ee');txt(66,Y(v)+4,v,'end')}
 ids.forEach((index,i)=>s+='<polyline fill="none" stroke="'+['#354ca3','#ba5a17','#087964'][i]+'" stroke-width="'+(i===0?3:1.7)+'" stroke-dasharray="'+(i===1?'4 4':'')+'" points="'+r.map(a=>X(a[0]).toFixed(2)+','+Y(a[index]).toFixed(2)).join(' ')+'"/>');
 for(let i=0;i<=6;i++)txt(X(end*i/6),top+h+18,(end*i/6).toFixed(2)+' s');
 }
 panel(30,195,[1,3,m],'추력 합 (N)');panel(295,142,[2],'추력축에 직각인 명목 항력 (N)');el('plot').innerHTML=s
}
el('flight').value='J06';['flight','window','model'].forEach(k=>el(k).onchange=plot);plot();
</script></body></html>'''
(home/'index.html').write_text(page,encoding='utf-8')
print('OK',len(frame),len(page),len(a))

