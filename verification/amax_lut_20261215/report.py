"""Build a local comparison, with static SVGs and a synchronized time cursor."""
from html import escape
import json


def render(data,out):
    runs=[r for r in data if 'series' in r]
    labels=['기존 예측 1','기존 예측 2']+['2D LUT '+str(i+1) for i in range(len(runs)-2)]
    colors=['#ac4728','#cf7921','#0068b1','#007d65']
    def label(i):
        return f'<b style="color:{colors[i%4]}">{labels[i]}</b>'
    s='''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>AMAX | 추력 예측 모델 비교</title>
<style>
body{max-width:1060px;margin:0 auto;padding:3vw;background:#f4f7fa;color:#172f45;font:16px/1.6 "Malgun Gothic",sans-serif}
h1,h2,h3{letter-spacing:-.045em;margin:10px 0}h1{font-size:clamp(23px,4vw,36px)}
article,section{background:white;border:1px solid #d9e4ed;border-radius:12px;padding:16px 22px;margin:16px 0;overflow:auto}small,footer{color:#536b7f}
table{width:100%;border-collapse:collapse;font-size:15px}th,td{padding:8px;white-space:nowrap;border-bottom:1px solid #e4ebf2;text-align:right}th:first-child,td:first-child{text-align:left}
nav{position:sticky;top:0;background:#f4f7fa;display:flex;align-items:center;gap:10px;flex-wrap:wrap;padding:12px 0}input{flex:1;min-width:120px}svg{display:block;width:100%;cursor:crosshair}text{font-size:14px;fill:#4a637e}
.grid{stroke:#deebf3}b{margin-right:10px}div,nav{font-size:14px;font-variant-numeric:tabular-nums}code{font-size:13px}footer{font-size:14px}
</style><body><small>PX4 SITL · GAZEBO &nbsp;/&nbsp; T022 &nbsp;/&nbsp; 2026.12.15</small>
<h1>AMAX 동역학에서 추력 예측 모델 비교</h1>
<p>동일한 AMAX 2826 KV700, APC 9×6E/EP 기체 모델로 실행했다. 50 m 이륙 후 Hold에서 진입했다. 목표 추력 명령은 0.85, 계획 감속 지점은 1,700 m, 거리 제한은 2,000 m다.</p>
<article><table><tr><th>시험 항목</th>'''
    s+=''.join('<th>'+label(i)+'</th>' for i in range(len(runs)))+'</tr>'
    s+='<tr><td>자동 시험</td>'+''.join('<td>'+('통과' if r['passed'] else '실패')+'</td>' for r in runs)+'</tr>'
    for key,title,fmt in [
        ('entry','진입 추력 명령','.4f'),('max_command','최대 추력 명령','.3f'),('progress','천이 진행률 최고 기록','.1%'),
        ('speed_priority_diag_s','속도 우선 최초 확인 (s)','.1f'),('first10_min_h','첫 10초 최저 고도 편차 (m)','+.2f'),
        ('first10_max_h','첫 10초 최고 고도 편차 (m)','+.2f'),('first10_reconstructed_thrust_mae_N','첫 10초 총추력 예측 평균 절대오차 (N)','.2f'),
        ('height_min_delta_m','전체 최저 고도 편차 (m)','+.2f'),('height_max_delta_m','전체 최고 고도 편차 (m)','+.2f'),
        ('max_speed_kmh','최고 수평속도 (km/h)','.1f'),('recovery_wall_s','감속 시작 (s)','.2f'),
        ('offboard_s','Offboard 유지 시간 (s)','.2f'),('hold_speed_mps','Hold 전환 시 수평속도 (m/s)','.2f'),
        ('stopped_forward_m','정지 위치 (m)',',.1f'),('max_forward_m','최대 전진 거리 (m)',',.1f'),
        ('last_height_error_m','종료 고도 편차 (m)','+.2f'),('peak_rpm','최고 회전수 (rpm)',',.0f'),('above_s','권장 회전수 초과 시간 (s)','.2f')]:
        s+='<tr><td>'+title+'</td>'+''.join('<td>'+(format(r[key],fmt) if r.get(key)!=None else '—')+'</td>' for r in runs)+'</tr>'
    s+='</table></article><h2>Offboard 진입 후 첫 45초</h2><small>가로축은 초 단위다. 세로선은 슬라이더로 이동할 수 있다. Hold 전환 후에는 PX4에서 생성한 명령도 표시된다. 추력 예측은 Offboard 구간만 표시한다.</small><nav>'
    s+=''.join(label(i) for i in range(len(runs)))+'<input aria-label="비교 시점" type="range" min="0" max="44.96" step="0.08" value="10.96"><strong></strong></nav>'
    for k,title,a,b,refs in [('altitude','진입 고도 대비 편차 (m)',-6,6,[-5,5]),('vertical','수직속도 · 상승이 양수 (m/s)',-4,4,[-3,-1,1,3]),('speed','수평속도 (m/s)',0,80,[]),('command','총추력 명령',0,1,[.85]),('pitch','기체 피치 (°)',-80,80,[]),('rpm','네 모터 중 최고 회전수 (rpm)',0,28000,[16666.67]),('actual','Gazebo 모터 총추력 (N)',0,240,[]),('predicted','로그로 재구성한 예측 총추력 (N)',0,240,[])]:
        def xx(t):return 65+t*20
        def yy(v):return 155-140*(v-a)/(b-a)
        s+=f'<section><h3>{title}</h3><svg viewBox="0 0 998 185" data-key="{k}">'
        for j in range(5):
            val=a+(b-a)*j/4
            s+=f'<path class="grid" d="M65 {yy(val)}H965"/><text x="58" y="{yy(val)+4}" text-anchor="end">{val:g}</text>'
        for t in range(0,46,5):
            s+=f'<path class="grid" d="M{xx(t)} 15V155"/><text x="{xx(t)}" y="177" text-anchor="middle">{t}</text>'
        for val in refs:s+=f'<path stroke="#ac4740" stroke-dasharray="4 4" d="M65 {yy(val):.2f}H965"/>'
        for i,r in enumerate(runs):
            points=' '.join(f'{xx(t):.2f},{yy(v):.2f}' for t,v in zip(r['series']['s'],r['series'][k]) if v is not None)
            dash=' stroke-dasharray="6 4"' if i%2 else ''
            s+=f'<polyline points="{points}" stroke="{colors[i%4]}" fill="none" stroke-width="2.4"{dash}/>'
        s+='<path class="cursor" stroke="#152b3f" d="M65 13v144"/></svg><div></div></section>'
    s+='''<article><h3>해석 범위</h3>
<p>비교 대상은 같은 추진 모델을 사용한 이전 두 시험이다. 항력, 모터 응답 지연, DOB, 천이 로직, 안전 제한 및 PX4 설정을 유지했다. 제어기 소스에서 총추력과 해당 진단 비율을 계산하는 부분만 교체했다.</p>
<p>고도는 PX4의 추정값이다. 전체 통계는 진입 절차부터 Hold 전환 후 31초까지 계산했다. 속도 우선 시점은 1 Hz 진단의 최초 확인값이다. 예측 오차는 기록된 설정값과 자세·속도에서 총추력을 재계산해 Gazebo 모터 합계와 같은 시점에 비교한 값으로, 실제 모터 지연도 포함한다.</p>
<p>회전수 초과 시간은 Offboard 중 한 개 이상 모터가 16,667 rpm을 넘은 시간이다. 5 kg과 공칭 44.4 V, 호버 기반 손실 추정 및 10,000 rpm 대표 곡선에 의존한다. 실기의 부하 추력이나 안전성이 검증된 결과로 해석할 수 없다.</p></article><footer>'''
    for i,r in enumerate(runs):
        s+=label(i)+'<code>'+escape(r['run'])+'</code> · '+escape(', '.join(r['brake']+r['stop']))+'<br>'
    for r in data:
        if 'error' in r:s+='<br>중단된 실행 '+escape(r['run']+' '+r['error'])
    s+='</footer><script>const raw='+json.dumps([r['series'] for r in runs],separators=(',',':'))+',names='+json.dumps(labels)+',colors='+json.dumps(colors)+''';
const slider=document.querySelector('input'),graphs=document.querySelectorAll('svg');
function update(){
 const t=Number(slider.value);document.querySelector('strong').textContent=t.toFixed(2)+' s';
 graphs.forEach(g=>{g.querySelector('.cursor').setAttribute('transform','translate('+(20*t)+' 0)');
 g.nextElementSibling.innerHTML=raw.map((r,i)=>{const j=Math.round((t-r.s[0])/.08),v=r[g.dataset.key][j];return '<b style="color:'+colors[i%4]+'">'+names[i]+' '+(v==null?'—':v.toFixed(g.dataset.key==='command'?3:2))+'</b>'}).join('')})
}
slider.oninput=update;graphs.forEach(g=>g.onpointermove=e=>{const box=g.getBoundingClientRect();slider.value=((e.clientX-box.left)/box.width*998-65)/20;update()});update()</script></body></html>'''
    out.write_text(s)
