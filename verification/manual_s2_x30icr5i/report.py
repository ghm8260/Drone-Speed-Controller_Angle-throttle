from analyze import *
from html import escape
from xml.etree import ElementTree as ET
ref=[line for line in csv.DictReader((b/'traces.csv').open(encoding='utf-8-sig')) if line['variant']=='S2' and line['case']=='REF']
def orig(k):return np.array([float(row[k]) for row in ref])
rt=orig('time_s')
z=dyn('scheduler',(0,4,5,6,7,23))
last=np.flatnonzero(np.any(np.diff(z[:,1:5],axis=0)!=0,axis=1))[-1]+1
tz=z[:,0]-on/1e6
assert abs(tz[last]-52.812)<1e-3 and np.allclose([T,H,L,F,R],[29.728,29.748,43.356,43.368,48.372])
i=tz>=51
np.savetxt(d/'gazebo_end.csv',np.column_stack([tz[i],z[i]]),header='time_after_entry_s,sim_s,raw0,raw1,raw2,raw3,tilt_deg',comments='',fmt='%.8f',delimiter=',')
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
ev=[(H,'Hold'),(L,'RC 상실'),(R,'RTL')]
def page():
 yield '''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>S2 수동 비행 분석 · 2026.12.16</title>
<style>body{font:15px/1.7 "Malgun Gothic",sans-serif;color:#152d43;margin:0;background:#eff4f7;word-break:keep-all}main{max-width:1050px;margin:20px auto;padding:10px}header,section{padding:22px 28px;border-radius:14px;background:white;margin-bottom:15px}header{color:#fff;background:#132e45}h1,h2,h3,p{margin:5px 0 12px}h1{font-size:26px}h2{font-size:20px}h3{font-size:16px;margin-top:17px}small{color:#84e0d7}table{width:100%;border-collapse:collapse}th,td{padding:7px;text-align:left;border-bottom:1px solid #dce5ee}th{background:#eff5fa}article{overflow-x:auto}svg{width:100%;min-width:680px}span{margin-right:20px;font-weight:bold}.leg{font-size:14px}aside{background:#edf3f8;padding:11px 15px;border-radius:7px;margin:10px 0}a{color:#00626c}code{overflow-wrap:anywhere}strong{color:#006d6e}</style>
<main><header><small>2026.12.16 · PX4 SITL / v261216 · S2 / AMAX 2826 · REF</small>
<h1>가속은 기준 시험과 일치했다. 감속과 종료 과정은 달랐다.</h1>
<p>고속에서 가상 RC 스위치가 OFF로 바뀌어 PX4가 제어를 넘겨받았다. 그 뒤 조종 신호가 끊겨 자동 복귀가 시작됐다. 착륙하기 전에 PX4 기록이 끝났다.</p></header>
<section><h2>01　S2 제어 구간</h2><p>Offboard 진입 시각을 0초로 두었다. PX4의 시뮬레이션 시각은 8,390.320초, 진입 고도는 50.212 m다. 속도는 수평 지상속도다.</p>
<table><tr><th>지표</th><th>이번 수동 시험</th><th>S2 기준 시험</th></tr>
<tr><td>첫 10초 최대 절대 고도 오차</td><td>0.139 m</td><td>0.161 m</td></tr>
<tr><td>12~25초 고도 오차 RMS</td><td>0.126 m</td><td>0.162 m</td></tr>
<tr><td>쓰로틀 명령 85% 도달</td><td>6.22초</td><td>6.18초</td></tr>
<tr><td>최고 속도</td><td>223.54 km/h</td><td>223.52 km/h</td></tr>
<tr><td>Hold 진입 시점</td><td>29.75초</td><td>42.79초</td></tr>
<tr><td>Hold 진입 시 속도</td><td>223.51 km/h</td><td>0.34 km/h</td></tr></table>
<h3>수평 속도 (km/h)</h3>'''
 yield chart(0,53,0,240,[0,60,120,180,240],[(grid,v*3.6,'수동 시험'),(rt,orig('kmh'),'S2 기준 시험')],ev)
 yield '''<p>기준 시험은 32.48초에 계획 감속을 시작했다. 이번에는 29.75초, 전진거리 1,531 m에서 제어가 전환돼 1,700 m 계획 감속은 실행되지 않았다. 두 시험의 종료 성능을 직접 비교할 수 없다.</p>
<h3>진입 고도 대비 변화 (m)</h3>'''
 yield chart(0,53,-.55,.15,[-.5,-.4,-.3,-.2,-.1,0,.1],[(grid,q,'PX4 추정'),(grid,col(tg,gh),'Gazebo 위치 기준')],ev)
 yield '''<p>S2가 활성화된 동안 PX4 고도 편차는 −0.183~+0.046 m, Gazebo 위치 기준 편차는 −0.266~+0.058 m였다. Hold 직후에는 각각 최대 0.327 m, 0.487 m 하락했다. 두 고도는 각자 진입 때의 값을 기준으로 계산했다.</p>
<aside>12~25초 평균 속도 223.47 km/h, 평균 피치 −66.45°, 쓰로틀 명령 85.0%. Gazebo의 20 ms 기록 구간에서 실제 최대 소요 시간은 20.40 ms였다. 제어기 주기 초과나 시각 불연속 경고는 없었다.</aside></section>
<section><h2>02　고속 Hold 전환</h2>
<p>29.728초에 Offboard 스위치가 OFF가 됐고 20 ms 뒤에 PX4가 Hold로 바뀌었다. 직전과 직후에 기록된 피치 명령은 −66.46°와 +45.00°였다. 실제 피치는 약 0.5초 후 수평을 지나 최대 +44.0°에 도달했다.</p>
<h3>피치 (°) · Hold 전후 확대</h3>'''
 yield chart(29,33,-80,60,[-75,-50,-25,0,25,50],[(ta,P,'실제 자세'),(grid,held(tu,PS,grid),'명령')],ev[:1],.5)
 yield '<h3>쓰로틀 명령 (%) · Hold 전후 확대</h3>'
 yield chart(29,33,0,100,[0,25,50,75,100],[(grid,us,'PX4 자세 설정값의 정규화 추력')],ev[:1],.5)
 yield '''<p>Hold 전 32 ms와 후 16 ms에 기록된 쓰로틀 명령은 85.0%와 20.65%였다. 피치 각속도는 전환 직후 267°/s까지 증가했다. 이 값은 시뮬레이션의 기체 응답이다.</p>
<h3>Hold 중 속도 변화 (m/s)</h3>'''
 speedsp=np.hypot(ls['vx'],ls['vy'])
 yield chart(29.7,48.4,0,65,[0,12,25,40,55],[(grid,v,'수평 속도'),(ts(ls),speedsp,'PX4 위치 제어의 수평 속도 목표')],ev[1:],2)
 yield '''<p>PX4는 전환 당시 속도로 제동 거리를 예측해 약 679 m 앞에 항법 목표를 잡았다. 이 값은 실제 정지 거리와 다르다. 속도 목표가 약 12 m/s로 유지되면서 실제 속도는 8.72 m/s까지 떨어졌다가 11.73 m/s로 다시 증가했다. 관측 최대 전진거리는 1,765.8 m로, Hold 전환 위치에서 약 234.4 m 더 이동했다.</p></section>
<section><h2>03　가상 RC 상실과 시뮬레이션 종료</h2>
<table><tr><th>경과 시간</th><th>PX4와 Gazebo 기록</th></tr>
<tr><td>43.356초</td><td>PX4가 조종 신호 상실을 기록했다. 스위치 OFF와는 13.63초 차이가 있다.</td></tr>
<tr><td>43.368초</td><td>비상 동작이 시작돼 5초간 Hold를 유지했다.</td></tr>
<tr><td>48.372초</td><td>자동 복귀(RTL)에 진입했다. 배터리 잔량은 약 50%, 배터리 경고 값은 0이었다.</td></tr>
<tr><td>52.792초</td><td>PX4 ULog가 끝났다. 마지막 기록은 고도 약 50 m, 시동 상태이며 착륙은 확인되지 않았다.</td></tr>
<tr><td>52.812초 이후</td><td>Gazebo의 네 모터 입력이 마지막 값으로 유지됐다. 56.212초에 기울기가 90°를 넘었다.</td></tr></table>
<h3>종료 직전 Gazebo 기체 기울기 (°)</h3>'''
 yield chart(51,59,0,180,[0,45,90,135,180],[(tz,z[:,5],'수직축 기준 기울기')],[(52.792,'PX4 기록 종료'),(57.232,'최대 164.4°')],1)
 yield '''<p>PX4 기록 이후 Gazebo만 약 5.8초 더 진행됐다. RC 신호가 왜 끊겼는지, PX4 프로세스가 어떤 이유로 멈췄는지는 로그만으로 확정할 수 없다. 콘솔의 배터리 경고음은 PX4가 다른 비상 동작에도 사용하는 소리다.</p>
<aside>재시험에서는 가상 RC를 계속 실행한다. 계획 감속을 보려면 자동 Hold까지 스위치 ON을 유지한다. 착륙과 시동 해제를 확인한 다음 시뮬레이션을 종료한다.</aside>
<p>모터 모델은 최대 23,680 rpm을 기록했다. 설정된 16,667 rpm은 경고용이며 출력을 제한하지 않는다. 이 수치는 실물 모터의 측정치가 아니다.</p></section>
<section><h2>자료와 분석 범위</h2><p><code>sitl/runs/manual_s2_x30icr5i/log/2026-12-16/03_37_36.ulg</code> · ULog 누락 0건 · 제어기 로그 · Gazebo 모터 및 스케줄러 기록. 기준 시험과 제어기, 모델 SDF, 제어기 설정 파일의 해시를 대조했다. 최대·최소값은 원본 표본, CSV는 20 ms 간격이다. 속도와 고도는 PX4 추정값을 기본으로 표시했다.</p>
<a href="flight.csv">비행 시계열 CSV</a>　<a href="gazebo_end.csv">종료 구간 CSV</a>　<a href="../v261215_vs_s2_20261216/results/report.html">기준 시험 보고서</a></section></main></html>'''
out=''.join(page())
assert out.count('<svg')==6 and all((d/k).is_file() for k in re.findall(r'href="([^"]+)"',out))
(d/'report.html').write_text(out,encoding='utf-8')
print('Report checked',len(out))
