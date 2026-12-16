from html import escape
from xml.etree import ElementTree as ET
import numpy as np,math,re
from pathlib import Path
d=Path(__file__).resolve().parent
def load(p):return np.genfromtxt(p/'flight.csv',delimiter=',',names=True)
x=load(d);old=load(d.parent/'manual_s2_x30icr5i')
t=x['time_s']; ot=old['time_s']
D=32.548;H=42.836;L=83.264;R=88.280
assert 223.8<x['speed_kmh'].max()<223.9 and 1868.1<x['forward_m'].max()<1868.2
assert np.array_equal(np.unique(x['mode']),[4,5,14])
colors=['#007c83','#cc571a','#526ba1']
def chart(start,end,lo,hi,marks,series,events=(),step=5):
 def x(tt):return 60+(tt-start)*902/(end-start)
 def y(val):return 208-157*(val-lo)/(hi-lo)
 def txt(xx,yy,s,c='#536579',anchor='middle'):
    return f'<text x="{xx:.2f}" y="{yy:.2f}" text-anchor="{anchor}" font-size="12" fill="{c}">{escape(str(s))}</text>'
 def line(x1,y1,x2,y2,c):
    return f'<path d="M{x1:.2f} {y1:.2f} L{x2:.2f} {y2:.2f}" stroke="{c}" stroke-width="1"/>'
 svg='<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1000 244">'
 for v1 in marks:
    svg+=line(60,y(v1),962,y(v1),'#dce3ec')+txt(49,y(v1)+4,v1,anchor='end')
 for v1 in np.arange(math.ceil(start/step)*step,end+.0001,step):
    svg+=txt(x(v1),228,f'{v1:g}')
 svg+=txt(980,228,'초')
 for k,(when1,label) in enumerate(events):
    svg+=line(x(when1),42,x(when1),208,'#9b5975')+txt(x(when1),33 if k%2==0 else 16,label,'#963559')
 for n,(t1,v1,legend) in reversed(list(enumerate(series))):
    sel=(t1>=start)&(t1<=end)
    points=' '.join(f'{x(a1):.2f},{y(b1):.2f}' for a1,b1 in zip(t1[sel],v1[sel]))
    svg+=f'<polyline fill="none" stroke="{colors[n]}" stroke-width="2.2" stroke-linejoin="round" points="{points}" stroke-dasharray="{("none","6 3","3 3")[n]}"/>'
 svg+='</svg>'
 ET.fromstring(svg)
 return '<div class="leg">'+''.join(f'<span style="color:{colors[n]}">{"━" if n==0 else "┄"} {s[2]}</span>' for n,s in enumerate(series))+'</div><article>'+svg+'</article>'

def page():
 yield '''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>S2 계획 감속 재시험 · 2026.12.16</title>
<style>body{font:15px/1.7 "Malgun Gothic",sans-serif;color:#152d43;margin:0;background:#eff4f7;word-break:keep-all}main{max-width:1050px;margin:20px auto;padding:10px}header,section{padding:22px 28px;border-radius:14px;background:white;margin-bottom:15px}header{color:#fff;background:#132e45}h1,h2,h3,p{margin:5px 0 12px}h1{font-size:26px}h2{font-size:20px}h3{font-size:16px;margin-top:17px}small{color:#84e0d7}table{width:100%;border-collapse:collapse}th,td{padding:7px;text-align:left;border-bottom:1px solid #dce5ee}th{background:#eff5fa}article{overflow-x:auto}svg{width:100%;min-width:680px}span{margin-right:20px;font-weight:bold}.leg{font-size:14px}aside{background:#edf3f8;padding:11px 15px;border-radius:7px;margin:10px 0}a{color:#00626c}code{overflow-wrap:anywhere}strong{color:#006d6e}</style>

<main><header><small>2026.12.16　·　17시 26분 종료　·　manual_s2_dp0zm1ex</small>
<h1>S2가 계획 감속을 마치고 정지 상태에서 Hold로 전환했다</h1>
<p>최대 전진거리 1,868.13 m　 /　 Hold 진입 속도 0.32 km/h　 /　 진입 후 31초 동안 수평 속도 0.09 m/s 미만</p></header>
<section><h2>01　직전 수동 비행과 달라진 점</h2><p>시간은 각 비행의 Offboard 진입을 기준으로 한다. 이번 진입 고도는 50.409 m다. 속도는 PX4 추정 수평 지상속도이며 거리는 진입 기수 방향으로 투영했다.</p>
<table><tr><th>지표</th><th>이번 수동 비행</th><th>직전 수동 비행</th><th>S2 자동 기준 시험</th></tr>
<tr><td>최고 속도 (km/h)</td><td>223.82</td><td>223.54</td><td>223.52</td></tr>
<tr><td>85% 명령 도달 (초)</td><td>6.24</td><td>6.22</td><td>6.18</td></tr>
<tr><td>초기 10초 최대 고도 오차 (m)</td><td>0.185</td><td>0.139</td><td>0.161</td></tr>
<tr><td>12~25초 고도 오차 RMS (m)</td><td>0.172</td><td>0.126</td><td>0.162</td></tr>
<tr><td>계획 감속</td><td>실행</td><td>수동 전환으로 미실행</td><td>실행</td></tr>
<tr><td>Hold 진입 속도 (km/h)</td><td>0.32</td><td>223.51</td><td>0.34</td></tr>
<tr><td>감속 중 최대 피치 각속도 (°/s)</td><td>33.95</td><td>267.10</td><td>33.39</td></tr>
<tr><td>최대 전진거리 (m)</td><td>1,868.13</td><td>1,765.77</td><td>1,868.92</td></tr></table>
<h3>수평 속도 (km/h)</h3>'''
 yield chart(0,50,0,240,[0,60,120,180,240],[(t,x['speed_kmh'],'이번 비행'),(ot,old['speed_kmh'],'직전 비행')],[(29.748,'직전 Hold'),(D,'이번 1,700 m'),(H,'이번 Hold')])
 yield '''<aside>직전에는 1,531 m에서 RC 스위치가 꺼져 고속으로 PX4에 제어권을 넘겼다. 이번에는 스위치가 켜진 상태에서 S2가 감속을 마치고 Hold를 요청했다. 고속에서 수동 해제한 경우의 급격한 자세 변화는 이 시험으로 해결 여부를 판단할 수 없다.</aside></section>
<section><h2>02　감속과 인계</h2><p>제어기 시계 기준 32.510초에 계획 감속을 기록했다. PX4 시각으로 1,700 m를 처음 넘긴 시점은 32.548초다. 아래 그래프에서는 PX4 시각을 사용했다.</p>'''
 e=[(D,'1,700 m'),(H,'Hold')]
 yield '<h3>피치 (°)</h3>'+chart(28,46,-80,50,[-75,-50,-25,0,25,50],[(t,x['pitch_deg'],'이번 실제 피치'),(t,x['pitch_sp_deg'],'이번 명령'),(ot,old['pitch_deg'],'직전 실제 피치')],e,2)
 yield '<h3>쓰로틀 명령 (%)</h3>'+chart(28,46,0,100,[0,25,50,75,100],[(t,x['throttle_pct'],'이번 명령'),(ot,old['throttle_pct'],'직전 명령')],e,2)
 yield '''<p>42.820초에 Hold를 요청했고 42.836초에 PX4가 모드를 바꿨다. 전환 전후 가장 가까운 두 명령에서 피치는 +0.36°에서 +0.77°로, 쓰로틀은 13.76%에서 13.85%로 바뀌었다. 전환 시점부터 1초 이상 속도 0.1 m/s 이하를 유지했다.</p>
<h3>Offboard 진입 고도 대비 변화 (m)</h3>'''
 yield chart(0,75,-.4,.1,[-.4,-.3,-.2,-.1,0,.1],[(t,x['dh_m'],'PX4 추정값'),(t,x['gazebo_dh_m'],'Gazebo 위치')],e,10)
 yield '''<p>진입부터 Hold 후 31초까지 최대 하락은 PX4 기준 0.205 m, Gazebo 기준 0.359 m였다. 각자 진입 시의 고도를 뺀 값이다. Hold 전환 이후 RC 상실 전까지 PX4 고도 편차는 −0.016~+0.022 m였다.</p></section>
<section><h2>03　Hold 이후 RC 신호 상실과 자동 복귀</h2>'''
 yield chart(74,98,0,24,[0,5,10,15,20],[(t,x['speed_kmh'],'수평 속도 (km/h)')],[(80.548,'스위치 OFF'),(L,'조종 신호 상실'),(R,'RTL')],2)
 yield '''<table><tr><th>진입 후</th><th>관측 내용</th></tr>
<tr><td>80.548초</td><td>이미 Hold 상태에서 RC 스위치가 OFF로 바뀌었다.</td></tr>
<tr><td>83.264초</td><td>PX4에서 Manual control lost 이벤트가 발생했다. 신호가 끊긴 구체적인 원인은 기록에 없다.</td></tr>
<tr><td>83.276초</td><td>Failsafe가 시작됐다. 배터리 경고 값은 0, 잔량은 약 50%였다.</td></tr>
<tr><td>88.280초</td><td>5초 대기 후 복귀 모드로 전환했다.</td></tr>
<tr><td>97.552초</td><td>PX4 로그가 끝났다. 기체는 고도 약 50.42 m에서 복귀 중이며 착륙·시동 해제 기록은 없다.</td></tr>
<tr><td>101.216초</td><td>Gazebo 스케줄러 기록이 끝났다. 97.576초부터 모터 입력 4개가 고정된 채 기체 기울기가 5.3°에서 51.9°로 커졌다.</td></tr></table>
<h3>추가 확인 사항</h3>
<p>진입 약 36초 전 대기 중 vehicle_status 표본 나이가 0.807초로 0.8초 한계를 넘었다가 회복했다. S2 동작 중에는 제어기 중단과 시각 불연속이 기록되지 않았다. ULog 누락은 0건이다.</p>
<p>모터 모델의 최대 회전수는 23,756 rpm이었다. 모델의 16,667 rpm 경고 기준을 넘은 구간은 약 4.6~33.7초로, 실기 측정값은 아니다.</p>
<aside>시뮬레이션을 끝낼 때는 가상 RC를 유지한 채 QGC에서 착륙과 시동 해제를 확인한 다음 종료한다.</aside>
<p>원본 <code>08_19_53.ulg</code>, 제어기 로그, PX4 콘솔, Gazebo 모터와 스케줄러 기록을 대조했다. S2 제어기, 모델 SDF, 설정 파일의 해시가 기준 시험과 일치했다. CSV는 20 ms 간격이고 극값은 원본 표본 기준이다.</p>
<a href="flight.csv">비행 시계열 CSV</a>　<a href="../manual_s2_x30icr5i/report.html">직전 비행 보고서</a>　<a href="../v261215_vs_s2_20261216/results/report.html">자동 기준 시험</a></section></main></html>'''
out=''.join(page())
assert out.count('<svg')==5 and 'nan,' not in out and all((d/k).is_file() for k in re.findall(r'href="([^"]+)"',out))
(d/'report.html').write_text(out,encoding='utf-8')
print(len(out),len(x),x['time_s'][-1])
