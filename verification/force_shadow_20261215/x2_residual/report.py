"""Render a static introduction and diagnostic traces without external dependencies."""
import pandas as pd, numpy as np
from pathlib import Path
import json
p=Path(__file__).resolve().parent
x=pd.read_csv(p/'x2_timeseries.csv')
f=pd.read_csv(p/'summary.csv')
assert abs(x.shadow.abs().mean()-3.39989)<1e-4 and abs(x.delta_drag.tail(250).mean()-4.0316)<1e-4
assert (x.t>24.51).sum()==250
points=x[['t','shadow','delta_drag','truth_drag','ideal_actual_axis']].round(5).values.tolist()
page="""<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>X2 추력 오차 분석</title>
<style>*{box-sizing:border-box}body{background:#eff4f7;color:#18364a;margin:0;font:16px/1.75 'Malgun Gothic',sans-serif}main{max-width:1020px;margin:28px auto;padding:0 3vw}header,section{padding:20px 24px;margin:16px 0;background:white;border:1px solid #dae5eb;border-radius:12px}header{border-top:5px solid #006f62}h1,h2{letter-spacing:-.04em;line-height:1.4;margin:8px 0 14px}h1{font-size:clamp(24px,3vw,32px)}h2{font-size:21px}header b,a,small{color:#00685a}p{margin:10px 0}small{font-size:14px}table{font-size:15px;border-collapse:collapse;width:100%;white-space:nowrap}th,td{padding:8px 10px;text-align:right;border-bottom:1px solid #dde8ef}th:first-child,td:first-child{text-align:left}th{background:#edf4f8}.scr{overflow:auto}.note{background:#fff3dd;border-left:4px solid #bb6d0c;padding:12px}nav{display:flex;gap:13px;flex-wrap:wrap;margin:10px 0;font-weight:600;font-size:14px}button{border:1px solid #c1d4df;background:#fff;color:#19405c;font:inherit;padding:4px 10px;cursor:pointer;border-radius:6px}button[aria-pressed=true]{background:#096955;color:white}svg{width:100%;min-width:630px;display:block;cursor:crosshair}svg text{font:14px sans-serif;fill:#476072}input{width:100%}output{font-size:14px;font-variant-numeric:tabular-nums}footer{font-size:14px}</style>
<main><header><small>PX4_velocity　 /　 Shadow X2　 /　 2026.12.16</small>
<h1>고속 구간에서 추력을 약 4 N 크게 추정한 이유</h1>
<p>추력축과 직각인 방향에서 맞춘 항력 배율을 추력축 방향에도 적용했다. 감속 직전 5초 동안 이 방법으로 계산한 축 방향 항력은 Gazebo보다 <b>4.032 N</b> 컸고 추력도 <b>4.020 N</b> 크게 추정됐다.</p>
<p>기존 X2 비행의 수신 기록과 Gazebo 힘 기록을 다시 계산했다. 모든 비교는 사후 분석이며 제어 명령에 반영하지 않았다.</p></header>
<section><h2>1 · 천이와 고속 구간의 차이</h2>
<p>양수는 추력을 크게 추정했거나 추력에 반대되는 항력을 크게 계산했다는 뜻이다. 그래프의 두 선이 고속 구간에서 거의 겹친다.</p>
<nav><button onclick="set(0)" aria-pressed="true">감속 전 전체</button><button onclick="set(1)">천이 확대</button><button onclick="set(2)">마지막 5초</button></nav>
<nav><span style="color:#173c72">━ 추력 오차</span><span style="color:#d0660c">┄ 축 방향 항력 오차</span><span style="color:#00816d">━ Gazebo 항력 대입 후 추력 오차</span></nav>
<div class="scr"><svg id="plot" viewBox="0 0 900 315" aria-label="초 단위 추력 및 항력 오차"></svg></div>
<input type="range" id="r" min="0" aria-label="표본 선택"><output id="out"></output>
<p>Offboard 진입 약 9.01초 뒤 속도 우선으로 전환했고 29.51초에 감속을 시작했다. 가로축은 진입 후 시간, 세로축은 오차(N)다.</p>
<div class="scr"><table><tr><th>평균 절대 오차 (N)</th><th>기존 LUT</th><th>Shadow</th><th>Gazebo 항력 대입</th></tr>
<tr><td>천이</td><td>8.338</td><td>2.269</td><td>0.785</td></tr>
<tr><td>속도 우선</td><td>21.389</td><td>3.896</td><td>0.020</td></tr>
<tr><td>감속 직전 5초</td><td>21.501</td><td>4.020</td><td>0.017</td></tr>
<tr><td>감속 전 전체</td><td>17.407</td><td>3.400</td><td>0.253</td></tr></table></div>
<p>항력 기록만 대입한 비교에서는 실시간으로 받은 속도, 자세, 추력 명령, LUT, 추력 보정 로직과 채점 시각을 유지했다. 항력 기록을 ±20 ms 이동해도 속도 우선 구간의 평균 절대 오차는 0.022 N 이하였다.</p></section>
<section><h2>2 · 마지막 5초의 힘 분해</h2>
<p>추력축에 수직인 항력의 크기는 모델 45.213 N, Gazebo 45.214 N으로 잘 맞았다. 이 방향에서 필요한 배율은 0.9608이고 추력축 방향에 필요한 배율은 0.9040이다. 수직 성분에 맞는 배율을 정확히 대입해도 추력 오차가 평균 4.041 N 남았다.</p>
<div class="scr"><table><tr><th>추력축에 반대되는 힘</th><th>모델 (N)</th><th>Gazebo (N)</th><th>차이 (N)</th></tr>
<tr><td>기체 항력</td><td>65.073</td><td>57.560</td><td>+7.513</td></tr>
<tr><td>로터 항력</td><td>3.099</td><td>6.580</td><td>−3.481</td></tr>
<tr><td>합계</td><td>68.172</td><td>64.140</td><td>+4.032</td></tr></table></div>
<p>같은 가속도를 설명하려면 추력축에 반대되는 힘을 크게 잡은 만큼 추력을 더 크게 계산하게 된다. 기존 LUT는 61.446 N, Gazebo 추력은 82.947 N, Shadow 추정은 86.967 N이었다. 속도 우선 구간에서는 보정 제한과 3~6 N 소신호 억제가 개입하지 않았다.</p>
<p>기체 항력은 기준의 85%, 로터 항력계수는 115%다. 기존 로터 항력식의 유효 각속도를 rpm으로 환산하면 약 13,628이고 Gazebo의 평균 축 회전수는 24,161 rpm이다. 전자는 항력식의 대리 변수다. 기체와 로터 배율을 시험 설정값으로 고정하면 추력 편향은 −2.848 N이고, 여기에 기록한 평균 축 회전수까지 대입하면 +0.019 N이다. 항력 배율 하나로는 두 항력의 상대적인 크기와 방향 차이를 동시에 반영하기 어렵다.</p>
<p>별도 로그에서도 같은 방향의 오차가 나타났다. X2와 같은 전진비 배율 1.07에서 기체와 로터 항력 배율을 뒤집은 X4의 속도 우선 추력 평균 절대 오차는 0.876 N이었다. X2는 3.929 N이었다. 두 비행의 속도와 자세도 달라 단일 계수의 인과 효과로 해석할 수 없다.</p>
<p class="note">전진비 축 배율은 추력계수 곡선을 Cₜ(J / Kⱼ)로 평가하는 설정이다. Kⱼ가 1.07인 X2에서는 같은 J에서 곡선의 왼쪽을 조회한다. 감소 구간에서는 같은 회전수와 전진비에서 추력계수가 더 크다.</p></section>
<section><h2>3 · 천이 중 순간 오차</h2>
<p>5.912초에 추력 오차가 +5.666 N으로 최대였다. 같은 시점에 항력만 기록값으로 바꾸면 +3.079 N이 남았다. 속도 변화량도 시뮬레이터의 힘을 적분한 이상적인 값으로 교체하자 +0.221 N까지 줄었다. 이때 LUT와 추정기의 입력 특성 계산은 원래 값을 유지했다.</p>
<p>속도 변화량과 힘 사이의 시각 및 측정 불일치도 영향을 준다. 3~9초 구간의 64 ms 평균 가속도를 비교했을 때 약 18 ms 정렬에서 차이가 가장 작았지만, RMS 차이는 1.665에서 1.661 m/s²로 작게 변했다. 특정 센서의 고정 지연이 원인이라고 단정할 근거는 부족하다.</p>
<p>힘 기록은 원인 분리용으로만 사용했다. 이 시험은 실기 추정 성능이나 폐루프 안정성을 검증하지 않는다. 5 kg 시뮬레이션과 해당 로그에 한정된 결과다.</p></section>
<footer><a href="summary.csv">구간별 수치</a>　<a href="x2_timeseries.csv">시간 이력</a>　<a href="independent.csv">독립 로그</a>　<a href="lag.csv">시각 정렬 비교</a>　<a href="analyze.py">재현 코드</a></footer></main>
<script>
const data=DATA,svg=document.querySelector('#plot'),r=document.querySelector('#r'),out=document.querySelector('#out');
let q,X,Y;
function set(i){
 document.querySelectorAll('button').forEach((v,j)=>v.setAttribute('aria-pressed',String(i===j)));
 q=data.filter(d=>i===0||(i===1?d[0]<9.01:d[0]>24.51));
 let lo=q[0][0],hi=q.at(-1)[0],a='';
 X=t=>63+810*(t-lo)/(hi-lo);Y=v=>i===2?268-47*v:148-20*v;
 for(let j=i===2?0:-6;j<=6;j+=2)a+='<path d="M63 '+Y(j)+' H873" stroke="#cbd9e0"/><text x="49" y="'+(Y(j)+5)+'" text-anchor="end">'+j+'</text>';
 for(let j=Math.ceil(lo-.02);j<=hi;j+=i===0?5:1)a+='<text text-anchor="middle" x="'+X(j)+'" y="301">'+j+' s</text>';
 for(let j of [1,2,3])a+='<path d="M'+q.map(d=>X(d[0]).toFixed(2)+' '+Y(d[j]).toFixed(2)).join(' L')+'" fill="none" stroke="'+['','#173c72','#d0660c','#00816d'][j]+'" stroke-width="'+(j===1?3:1.8)+'" '+(j===2?'stroke-dasharray="5 4"':'')+'/>';
 svg.innerHTML=a+'<path id="v" stroke="#637789" stroke-dasharray="4 4"/>';
 r.max=q.length-1;r.value=i===2?112:295;show()
}
function show(){let d=q[+r.value];document.querySelector('#v').setAttribute('d','M'+X(d[0])+' 18 V275');out.textContent=d[0].toFixed(3)+' s　 추력 오차 '+d[1].toFixed(3)+' N　 항력 오차 '+d[2].toFixed(3)+' N　 항력 대입 후 '+d[3].toFixed(3)+' N'}
r.oninput=show;svg.onpointermove=e=>{let b=svg.getBoundingClientRect();r.value=Math.max(0,Math.min(q.length-1,Math.round(((e.clientX-b.left)/b.width*900-63)/810*(q.length-1))));show()};set(0)
</script></html>"""
(p/'report.html').write_text(page.replace('=DATA,','='+json.dumps(points,separators=(',',':'))+','),encoding='utf8')

