"""Self-contained report with linked time cursor, no external resources."""
import json, csv, html
from pathlib import Path
here=Path(__file__).resolve().parent
allruns=json.loads((here/'result.json').read_text())
valid=[r for r in allruns if 'error' not in r]
ordered=sorted(valid,key=lambda r:r['plant']!='baseline')
assert [r['plant'] for r in ordered]==['baseline','amax2826','amax2826']
b,x,y=ordered
assert b['passed'] and 'hard' in x and 'final_10s_height_error_range' in y
labels=['기존 모델','AMAX 1차','AMAX 2차']
colors=['#496590','#bd421e','#008477']
series=[]
for item in ordered:
    p=here.parents[1]/'sitl/runs'/item['run']/'comparison.csv'
    with p.open() as f:
        series.append([{k:round(float(v),4) for k,v in line.items()} for line in csv.DictReader(f)])
def graph(k,label,unit,lo,hi,steps,refs):
    def y(v):return 20+132*(hi-v)/(hi-lo)
    s=f'<section><h3>{label} <small>{unit}</small></h3><svg viewBox="0 0 1000 185" data-key="{k}">'
    for i in range(steps+1):
        v=lo+(hi-lo)*i/steps
        s+=f'<path class="grid" d="M60 {y(v)}H980"/><text x="50" y="{y(v)+4}" text-anchor="end">{v:g}</text>'
    for t in range(0,26,5):
        z=60+920*t/25
        s+=f'<path class="grid" d="M{z} 20V152"/><text x="{z}" y="175" text-anchor="middle">{t}s</text>'
    for h in refs:s+=f'<path d="M60 {y(h)}H980" stroke="#a16632" stroke-dasharray="4 4"/>'
    for i,rows in enumerate(series):
        coords=' '.join(f'{60+920*r["s"]/25:.1f},{y(r[k]):.1f}' for r in rows)
        s+=f'<polyline points="{coords}" fill="none" stroke="{colors[i]}" stroke-width="2.5" opacity=".9" '+('stroke-dasharray="7 4"' if i==2 else '')+'/>'
    for t in [x['brake_s'],x['offboard_s']]:
        s+=f'<path d="M{60+920*t/25} 20v132" stroke="#755343" opacity=".45" stroke-dasharray="4 4"/>'
    return s+'<path class="cursor" d="M60 15v140" stroke="#16263b" opacity=".8"/></svg><div class="values"></div></section>'
s='''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>T022 · 동역학 비교</title><style>
body{max-width:1020px;margin:auto;padding:4vw;font:16px/1.65 "Malgun Gothic",sans-serif;color:#1b3042;background:#f6f8fb}
h1,h2,h3{letter-spacing:-.04em;margin:12px 0}h1{font-size:clamp(24px,4vw,36px)}h3{font-size:17px}
small,footer{color:#52657a}section,article{background:white;padding:12px 22px;margin:14px 0;border-radius:12px;border:1px solid #dfe7ef}
svg{width:100%;display:block;cursor:crosshair}svg text{font:13px sans-serif;fill:#516478}.grid{stroke:#e0e8ef}table{width:100%;border-collapse:collapse;font-size:14px}td,th{white-space:nowrap;text-align:right;padding:8px;border-bottom:1px solid #dee5ec}th:first-child,td:first-child{text-align:left}
nav{position:sticky;top:0;background:#f6f8fb;padding:10px 0;display:flex;flex-wrap:wrap;align-items:center;gap:14px;font-size:14px}input{flex:1;min-width:100px}b{display:inline-block;margin-right:12px}code{font-size:12px}footer{font-size:14px}.values{font-variant-numeric:tabular-nums;font-size:14px}
</style><body><small>T022 &nbsp; / &nbsp; PX4 SITL + GAZEBO &nbsp; / &nbsp; 2026.12.15</small><h1>추진 모델 변경 후 천이와 Hold 전환</h1>
<p>기존 제어기와 설정을 고정했다. 50 m 이륙 후 안정된 Hold에서 Offboard로 진입했다. 목표 추력 명령은 0.85, 계획 감속 지점은 1,700 m였다.</p>
<article style="overflow:auto"><table><tr><th>비교 항목</th><th>기존 모델</th><th>AMAX 1차</th><th>AMAX 2차</th></tr>'''
for title,key,fmt in [('진입 추력','entry','.4f'),('최대 추력 명령','max_thrust','.3f'),('천이 진행률 최고 기록','peak_progress','.1%'),('최대 수평속도 (km/h)','max_speed_kmh','.1f'),('최저 고도 편차 (m)','height_min_delta_m','+.2f'),('최고 고도 편차 (m)','height_max_delta_m','+.2f'),('최대 전진 거리 (m)','max_forward_m',',.1f'),('Hold 전환 (s)','offboard_s','.2f'),('전환 시 수평속도 (m/s)','hold_speed_mps','.2f'),('최종 고도 편차 (m)','last_height_error_m','+.2f')]:
    s+='<tr><td>'+title+'</td>'+''.join('<td>'+format(r[key],fmt)+'</td>' for r in ordered)+'</tr>'
s+='''<tr><td>종료 사유</td><td>정상 감속 후 인계</td><td>상승 속도 초과</td><td>회복 시간 초과</td></tr></table></article>
<h2>두 번 모두 천이 중 하강하면서 감속이 시작됐다</h2>
<p>약 11.4초에 두 시험 모두 하강 속도가 1 m/s를 넘었다. 그때 고도는 기준보다 약 3.2 m 낮았다. 고도 편차 기준인 5 m에 도달하기 전에 수직속도 조건이 먼저 작동했다.</p>
<p>1차는 감속 중 상승 속도가 3 m/s를 넘어 약 14.82초에 Hold로 바뀌었다. 2차는 회복 마지막 10초간 고도 오차가 +0.38~+0.42 m에 머물렀다. 정상 인계에 필요한 고도 오차 0.30 m 미만을 유지하지 못해 회복 시작 70초 뒤 시간 초과로 종료됐다.</p>
<h2>Offboard 진입 후 첫 25초</h2><small>세로 점선은 1차 감속 및 Hold 진입 시점이다. 이후 1차 곡선은 PX4 Hold 동작을 포함한다. 수직속도는 상승이 양수다. 슬라이더 또는 그래프를 움직이면 같은 시점의 값을 비교할 수 있다.</small><nav>'''
s+=''.join(f'<b style="color:{c}">{l}</b>' for c,l in zip(colors,labels))
s+='<input type="range" min="0" max="624" value="285" aria-label="진입 후 시간"><strong></strong></nav>'
for row in [('delta_h','진입 고도 대비 편차','m',-6,6,6,[-5,5]),('vup','수직속도','m/s',-4,4,4,[-3,-1,1,3]),('collective','PX4 총추력 설정값','0–1',0,1,5,[.85]),('pitch','기체 피치','°',-90,90,6,[]),('speed','수평속도','m/s',0,100,5,[])]:
    s+=graph(*row)
s+='''<article><h3>해석 범위</h3><p>새 모델은 5 kg과 공칭 44.4 V를 가정해 호버 한 점으로 손실을 추정했다. 두 시험의 모터 최고 회전수는 약 21,440 rpm으로, 모델에 기록한 권장 한계 16,667 rpm을 넘었다. 이 구간의 실제 부하 추력은 확인되지 않았다.</p>
<p>기존 모델 첫 시도는 제어 주기 116.6 ms가 허용치 50 ms를 넘어 중단됐다. 표에는 재시험을 사용했다. 제어기 실행 파일, 제어기 YAML 및 PX4 실행 파일의 해시가 모두 일치했다.</p></article>
<footer>자료는 PX4 ULog, controller.log, 모터 CSV 및 자동 시험 기록을 사용했다. 천이 진행률은 약 1 Hz 진단 로그의 최대값이며, 고도 편차 범위는 Hold 전환 후 31초를 포함한다. 선 그래프는 40 ms 간격으로 보간했다.<br>'''
s+='<br>'.join(f'{l} · <code>{r["run"]}</code>' for l,r in zip(labels,ordered))
s+='</footer><script>const data='+json.dumps(series,separators=(',',':'))+',names='+json.dumps(labels)+',colors='+json.dumps(colors)+''';
const slider=document.querySelector('input'),graphs=document.querySelectorAll('svg');
function show(){let i=+slider.value;document.querySelector('strong').textContent=(i*.04).toFixed(2)+' s';
graphs.forEach(g=>{g.querySelector('.cursor').setAttribute('transform','translate('+(920*i/625)+' 0)');
g.nextElementSibling.innerHTML=data.map((d,n)=>'<b style="color:'+colors[n]+'">'+names[n]+' '+d[i][g.dataset.key].toFixed(g.dataset.key==='collective'?3:2)+'</b>').join('')})}
slider.oninput=show;graphs.forEach(g=>g.onpointermove=e=>{let box=g.getBoundingClientRect();slider.value=Math.round(((e.clientX-box.left)/box.width*1000-60)/920*625);show()});show()</script></body></html>'''
(here/'comparison.html').write_text(s)
