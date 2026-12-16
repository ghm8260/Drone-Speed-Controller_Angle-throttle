from pathlib import Path
import json, csv
from html import escape
base=Path(__file__).resolve().parent
folder=base/'results/timing'
def read(name):
    with (folder/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
runs=read('intervals.csv')
failed,retry=[x for x in runs if x['variant']=='S2' and x['case']=='R80']
assert failed['interrupted']=='True' and retry['interrupted']=='False' and len(runs)==27
def section(r):return [a for a in read(r['run']+'.csv') if a['sensor']=='scheduler']
A,B=section(failed),section(retry)
assert len(A)==16 and len(B)==15 and all(abs(float(t['sim_ms'])-20)<.001 for t in A+B)
assert sum(int(x['over50_with_250ms']) for x in runs)==4 and sum(int(x['clock_warn']) for x in runs)==1
def x(t):return 62+900*(float(t)-90.8)/.32
def y(ms):return 345-1.26*float(ms)
def line(l,t,r,b,col,dash=''):
    return f'<line x1="{l}" x2="{r}" y1="{t}" y2="{b}" stroke="{col}" stroke-width="1.4" stroke-dasharray="{dash or "none"}"/>'
def label(l,t,msg,fill='#38516b',size=13,anchor='middle'):
    return f'<text x="{l}" y="{t}" font-size="{size}" text-anchor="{anchor}" fill="{fill}">{msg}</text>'
svg='<svg viewBox="0 0 1020 414" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="시뮬레이션 20 ms당 실제 소요 시간">'
for v in [0,50,100,150,200]:
    svg+=line(62,y(v),962,y(v),'#d5dee9')+label(48,y(v)+4,str(v),anchor='end')
for i in range(9):
    t=90.8+i*.04
    svg+=label(x(t),369,f'{t:.2f}')
svg+=label(510,401,'Gazebo 시뮬레이션 시간 (초)')+label(62,30,'실제 경과 시간 (ms)',anchor='start')
for row in A+B:
    w=float(row['elapsed_ms']);l=x(row['start_s']);r=x(row['end_s'])
    s=f"{float(row['start_s']):.3f} ~ {float(row['end_s']):.3f} s  /  {w:.3f} ms"
    if row in A:
        svg+=f'<rect x="{l+1}" y="{y(w)}" width="{r-l-2}" height="{345-y(w)}" fill="#c25729" rx="2"><title>{s}</title></rect>'
        if w>50:svg+=label((l+r)/2,y(w)-9,f'{w:.1f}','#c25729')
    else:
        svg+=f'<rect x="{l+1}" y="{y(w)-2.5}" width="{r-l-2}" height="5" fill="#008075"><title>{s}</title></rect>'
for t,msg,c,dy in [(float(failed['hold_cmd']),'90.936 s  Hold 요청','#803949',35),(float(failed['off']),'90.952 s  Hold 진입','#1c537b',59)]:
    svg+=line(x(t),dy+4,x(t),345,c,'4 4')+label(x(t)-6 if dy==35 else x(t)+6,dy,msg,c,14,'end' if dy==35 else 'start')
svg+='</svg>'
page="""<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>R80 제어 주기 지연 분석</title>
<style>
body{margin:0;background:#f2f6fa;color:#18334a;font:15px/1.7 'Malgun Gothic',sans-serif;word-break:keep-all}main{max-width:1040px;margin:26px auto;padding:0 12px}section,header{padding:24px;border-radius:12px;margin-bottom:14px;background:white;border:1px solid #dbe5ec}header{background:#132f45;color:white}h1,h2,p{margin:6px 0 12px}h1{font-size:26px}h2{font-size:19px}header small{color:#90e8d7}svg{width:100%;min-width:760px}article{overflow:auto}em{font-style:normal;color:#c25729}strong{color:#008075}table{border-collapse:collapse;width:100%}td,th{padding:8px 12px;border-bottom:1px solid #dde5ee;text-align:left}th{background:#f2f6fa}a{color:#176298}aside{background:#f0f5f9;border-radius:8px;padding:12px;font-size:14px}code{overflow-wrap:anywhere}</style>
<main><header><small>PX4 SITL · v261216 S2 · R80</small><h1>감속 중 발생한 제어 주기 초과</h1>
<p>두 위치 표본을 처리한 간격이 81.625 ms로 늘어나 50 ms 한계를 넘었다. 같은 순간 Gazebo의 시뮬레이션 진행도 크게 느려졌다.</p></header>
<section><h2>시뮬레이션 20 ms가 진행되는 데 걸린 시간</h2>
<em>■ R80 첫 비행</em>　<strong>━ R80 재시험</strong>　점선은 첫 비행의 PX4 이벤트다.
<article>"""+svg+"""</article><aside>막대와 녹색 선은 Gazebo 스케줄러가 시뮬레이션 20 ms마다 기록한 단조 시계 간격이다. 그래프에 마우스를 올리면 시간을 볼 수 있다. 제어기 실행 시간은 별도로 계측되지 않았다. 각 시험의 실제 기록 구간을 시뮬레이션 시각에 맞춰 표시했다. 재시험의 첫 구간은 90.816초에 시작한다. Offboard 진입 시각은 두 시험에서 약 0.41초 차이가 있다.</aside>
<p>90.920~91.000초에 물리 계산 20스텝이 진행되는 동안 645.0 ms가 지났다. 평균 실시간 배율은 0.124였다. 모터 4개와 기체 항력 기록에서도 최대 208~209 ms의 간격이 관찰됐다. 이들은 같은 시뮬레이터에서 실행된다.</p>
<p>첫 지연 구간은 Hold 요청과 겹친다. 90.952초에 Hold로 전환한 뒤 90.960~90.980초에 가장 긴 지연이 관측됐다. 209 ms를 제어기 중단을 유발한 수신 간격으로 해석하면 안 된다.</p></section>
<section><h2>오류 경로</h2>
<table><tr><th>측정 항목</th><th>관측값</th></tr>
<tr><td>ROS 2 타이머 / DDS 위치 발행 제한</td><td>10 ms / 50 Hz</td></tr>
<tr><td>PX4 위치 표본 시각 차이</td><td>16.000 ms</td></tr>
<tr><td>제어에 사용된 두 위치 콜백의 수신 시각 차이</td><td>81.625 ms</td></tr>
<tr><td>두 시계의 간격 차이</td><td>65.625 ms → DDS 시각 불연속 경고</td></tr>
<tr><td>제어기 시간 검사</td><td>81.625 ms &gt; 50 ms → ClockOrStaleState (오류 3)</td></tr>
<tr><td>제어기 비활성화</td><td>계획 감속 시작 후 6.219초</td></tr></table>
<p>PX4 위치 표본은 해당 구간에서 시뮬레이션 시각 기준 8 ms 간격을 유지했다. 별도 수신 기록의 표본 시각은 16 ms와 24 ms 간격이 번갈아 나타났다. ULog 누락은 27회 모두 0건이다. 이 기록만으로 DDS 전송 지연을 분리하거나 모든 메시지의 정상 전달을 보장할 수는 없다.</p>
<p>제어기에서 시간 검사는 힘 추정과 천이 예측보다 먼저 실행된다. 오류 당시에는 감속 중이어서 천이용 피치 제한과 진행률 후보 탐색이 비활성 상태였다.</p></section>
<section><h2>27회 비교와 해석 범위</h2>
<p>각 비행의 Offboard 진입부터 Hold 전환 후 0.25초까지 비교했다. R80 첫 시도에서만 Gazebo 20 ms 기록 간격이 실제 50 ms를 초과했다. R80 재시험의 최댓값은 20.81 ms였고, 나머지 26회 전체의 최댓값은 29.82 ms였다.</p>
<p>시뮬레이션의 실시간 진행 지연과 제어기 수신 시각의 불일치가 가장 유력하다. Windows와 WSL의 스케줄링, 프로세스별 CPU 대기, 디스크 대기, DDS 큐 지연 및 각 제어 호출의 계산 시간은 기록되지 않아 최초 병목은 특정할 수 없다.</p>
<aside>추가 검증에서는 위치 콜백 수신, 제어 타이머 시작, step 진입·종료, 명령 발행 시각을 같은 단조 시계에 기록하고 Gazebo 진행 시간 및 호스트 부하와 대조한다. 현재 제어기와 시간 제한은 유지했다.</aside>"""
page+='<p><a href="intervals.csv">전체 27회 간격 통계</a>　'+''.join(f'<a href="{q["run"]}.csv">{title}</a>　' for q,title in [(failed,'첫 비행 세부 기록'),(retry,'재시험 세부 기록')])+'<a href="../report.html">전체 비행 비교</a></p></section></main></html>'
(folder/'report.html').write_text(page,encoding='utf-8')
print('report validated',len(page),len(runs),len(A))
