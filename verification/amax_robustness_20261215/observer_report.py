"""Render the offline comparison from the saved CSVs."""
from pathlib import Path
import csv,json
here=Path(__file__).resolve().parent
def rows(name):
    with (here/name).open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
raw=rows('observer_windows.csv')
codes=['J01','J02','J03','REF','J05','J06','J07']
labels=['70%','80%','90%','100%','110%','120%','130%']
trace=rows('observer_trace.csv')
diag=rows('observer_diag.csv')
data={}
for k in codes:
    def points(items,keys):
        return [[round(float(r[s]),4) for s in keys.split()] for r in items if r['case']==k]
    data[k]={'t':points(trace,'time_s actual_N lut_N ct_oracle_N lut_up_mps2 curve_up_mps2 vup_mps J_mean'),
             'd':points(diag,'t vertical_disturbance dob_frozen')}
def table(head,body):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+i+'</th>' for i in head)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+i+'</td>' for i in row)+'</tr>' for row in body)+'</tbody></table></div>'
s='''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>전진비 오차와 외란 보상</title>
<style>body{font:15px/1.65 "Malgun Gothic",sans-serif;background:#f2f6fa;color:#133148;margin:0;font-variant-numeric:tabular-nums}main{max-width:1120px;margin:auto;padding:3vw}h1{font-size:clamp(23px,3vw,34px)}h2{font-size:21px;margin-top:0}h1,h2{letter-spacing:-.03em}section{border-radius:14px;background:white;padding:22px;margin:16px 0;border:1px solid #d9e4ed}header{border-top:5px solid #007568;padding-top:15px}small,aside{color:#48667a}aside{font-size:13px}button{background:#edf4f9;color:#16456b;border:0;border-radius:8px;padding:9px 15px;font:inherit;font-weight:700;cursor:pointer}button[aria-pressed=true]{background:#006858;color:white}nav{display:flex;gap:7px;flex-wrap:wrap}svg{display:block;width:100%;min-width:660px}svg text{fill:#395970;font-size:14px}.scroll{overflow:auto}table{font-size:14px;min-width:100%;border-collapse:collapse;white-space:nowrap;text-align:right}td,th{padding:8px 11px;border-bottom:1px solid #e5ebf0}th{background:#eaf2f8}td:first-child,th:first-child{text-align:left}a{color:#006858}b{font-weight:700}.warn{padding:12px;background:#fff2dc;color:#784a0b;border-left:4px solid #d28d31}li{margin:8px 0}</style>
<main><header><small>PX4 SITL　 /　 AMAX 2826　 /　 2D LUT　 /　 2026.12.15</small>
<h1>전진비에 따른 추력 오차와 수직 외란 보상</h1>
<p>전진비 축 120%에서 회복 직전 수직 추력 오차는 +4.57 m/s²에 상당했다. 외란 관측기 단독 보상 한계는 ±1.5 m/s²다. 같은 회전수에서 추력계수만 바꿔 계산한 오차도 +4.56 m/s²였다.</p></header>
<section><h2>전진비 축별 비행 기록</h2><nav>'''
s+=''.join(f'<button data-k="{k}">{label}</button>' for k,label in zip(codes,labels))
s+='''</nav><p id="note"></p><div class="scroll" id="plot"></div>
<aside>시간은 Offboard 진입부터 감속 요청까지다. 실선은 50 Hz 시뮬레이션 데이터로 계산한 값이다. 점은 약 1 Hz 진단값이며 빈 점은 관측기 갱신이 정지된 표본이다. 시간축은 조건에 따라 달라진다. 수직 추력 오차에는 항력 등 다른 힘을 포함하지 않았다. 관측기는 이와 달리 전체 가속도 잔차에 반응한다.</aside></section>
<section><h2>감속 요청 직전의 추력 오차</h2><p>각 조건에서 감속 시작 0.6초 전부터 0.1초 전까지 0.5초 평균을 비교했다. 오차의 부호는 시뮬레이터 추력에서 모델 추력을 뺀 값이다. 양수는 모델이 추력을 작게 예측한 경우다.</p>'''
before=[];active=[]
for k,label in zip(codes,labels):
    def get(period):return next(r for r in raw if r['case']==k and r['period']==period)
    r=get('before_recovery')
    before.append([label]+[f"{float(r[key]):.2f}" for key in ('avg_J','avg_thrust_N','avg_lut_N','avg_delta_N','avg_lut_up_mps2','avg_curve_up_mps2')])
    r=get('active')
    active.append([label,f"{float(r['end']):.2f}"]+[f"{float(r[key]):.2f}" for key in ('lut_mae_N','axis_oracle_mae_N','ct_oracle_mae_N')]+[r['near_limit_n']+' / '+r['diag_n'],f"{float(r['last_dob']):+.2f}"])
s+=table(['전진비 축','평균 J','모터 합 N','기존 LUT N','오차 N','수직 환산 m/s²','곡선 단독 m/s²'],before)
s+='''<p><small>곡선 단독 오차는 각 모터의 기록된 RPM과 J를 그대로 두고 Cₜ만 기준 곡선으로 되돌려 계산했다. 수직 환산은 추력축의 수직 투영과 설정 질량 5 kg을 사용했다. 각 조건의 자세, 속도, 시간은 서로 다르다.</small></p></section>
<section><h2>예측 방법 비교와 DOB 진단</h2><p>진입부터 감속 요청까지 동일한 비행 기록을 재생해 추력 평균 절대 오차를 계산했다. DOB 근접은 절댓값이 1.425 m/s² 이상인 진단 표본 비율이다. 마지막 값은 감속 전 마지막 진단 표본이다.</p>'''
s+=table(['전진비 축','기간 s','기존 LUT N','유입속도 보정 N','Cₜ만 보정 N','DOB 근접 표본','마지막 DOB m/s²'],active)
s+='''<p class="warn">두 보정 계산에는 실험에 주입한 전진비 축 비율을 정답으로 사용했다. 실제 비행 중 이 값을 알아낼 수 있는지, 폐루프 비행이 개선되는지는 검증하지 않았다.</p>
<ul><li>기존 LUT는 ULog의 자세와 속도에서 계산한 축방향 유입속도 및 25 ms의 1차 모터 응답을 적용한 추력 명령을 사용했다. 제어기의 내부 계산 시각과 일치하는 직접 측정값은 아니다.</li>
<li>유입속도 보정은 기존 LUT의 속도 입력을 Kⱼ로 나눴다. 부하와 평형 회전수도 함께 바뀐다.</li>
<li>Cₜ만 보정할 때는 기존 유입속도와 Cₚ로 평형 회전수를 구한 뒤 Cₜ₀(J / Kⱼ)를 적용해 표를 다시 계산했다. 시뮬레이터에 주입한 오차 구조와 같은 가정이다.</li></ul></section>
<section><h2>개선안과 검증 순서</h2><ol>
<li>시간을 맞춘 추력 명령, 모터 응답, 원시 수직 가속도 잔차, 제한 후 잔차, 갱신 정지 사유를 매 제어 주기 기록한다. 측정값을 미분할 때는 실제 센서 표본 간격의 유효성도 확인한다.</li>
<li>호버 추력 배율과 전진비에 따른 곡선 보정을 분리한다. 먼저 독립된 RPM·유입속도·추력 자료로 보정한 표를 시험한다. 측정 근거가 부족한 구간에서는 보정량을 제한하고 불확실성을 유지한다.</li>
<li>보정된 추력으로 관측기 잔차를 다시 계산해 이중 보상을 피한다. 천이 중에는 예측 오차 범위 양쪽에서 수직속도와 자세 추종 여유를 평가한다. 여유가 부족하면 자세 변화와 추력 증가를 함께 늦추고 필요 시 기존 회복 절차를 사용한다.</li>
<li>기존 13조건을 동일하게 반복한다. 보정값을 모르는 독립 조건에서도 검증하고, 회복 직전 수직속도, 속도 우선 진입, Hold 인계 속도, 정지 거리와 회전수 경고를 함께 비교한다.</li></ol></section>
<a href="report.html">기존 13조건 보고서</a>　·　<a href="observer_windows.csv">구간 통계</a>　·　<a href="observer_trace.csv">추력 이력</a>　·　<a href="observer_diag.csv">진단 이력</a></main>
<script>const data='''+json.dumps(data,separators=(',',':'))+''';
function draw(k){
 const {t,d}=data[k],max=t[t.length-1][0],gr='#00766a',bl='#2c60b5',or='#c65a24',dark='#162a47';
 const X=a=>74+890*a/max;
 let s='<svg viewBox="0 0 1000 600">';
 function txt(x,y,v,c=dark,anchor='start'){s+='<text x="'+x+'" y="'+y+'" style="fill:'+c+'" text-anchor="'+anchor+'">'+v+'</text>'}
 function line(a,b,c,e,col,dash=''){s+='<line x1="'+a+'" x2="'+c+'" y1="'+b+'" y2="'+e+'" stroke="'+col+'" stroke-dasharray="'+dash+'"/>'}
 function plot(y,lo,hi,curves){
  const Y=a=>y+205-195*(a-lo)/(hi-lo);
  for(let j=0;j<=4;j++){const n=lo+(hi-lo)*j/4;line(74,Y(n),964,Y(n),'#dde6ed');txt(62,Y(n)+4,n.toFixed(1),dark,'end')}
  for(let j=0;j<=5;j++){const n=max*j/5;txt(X(n),y+226,n.toFixed(1)+'s',dark,'middle')}
  if(lo<0){for(const n of [-1.5,1.5])line(74,Y(n),964,Y(n),or,'5 4')}
  for(let [i,c,dash] of curves)s+='<polyline fill="none" stroke="'+c+'" stroke-width="2.5" stroke-dasharray="'+dash+'" points="'+t.map(r=>X(r[0])+','+Y(r[i])).join(' ')+'"/>';
  if(lo<0)for(let [x,v,f] of d)s+='<circle cx="'+X(x)+'" cy="'+Y(v)+'" r="4.4" fill="'+(f?'white':dark)+'" stroke="'+dark+'" stroke-width="2"/>';
 }
 txt(74,24,'합산 추력 (N)');txt(270,24,'━ 모터 로그',gr);txt(460,24,'━ 기존 LUT',or);txt(650,24,'┄ Cₜ 보정 추정',bl);
 plot(40,0,Math.ceil(Math.max(...t.flatMap(r=>r.slice(1,4)))/40)*40,[[1,gr,''],[2,or,''],[3,bl,'5 4']]);
 txt(74,320,'수직 환산 (m/s²)');txt(265,320,'━ 추력 오차',gr);txt(450,320,'┄ 곡선 단독',bl);txt(632,320,'● DOB',dark);txt(790,320,'┄ ±1.5 한계',or);
 const lim=Math.max(2,Math.ceil(Math.max(...t.flatMap(r=>r.slice(4,6).map(Math.abs)))*1.05));
 plot(335,-lim,lim,[[4,gr,''],[5,bl,'5 4']]);document.getElementById('plot').innerHTML=s+'</svg>';
 for(const b of document.querySelectorAll('button')){b.setAttribute('aria-pressed',b.dataset.k===k);if(b.dataset.k===k)document.getElementById('note').textContent='전진비 축 '+b.textContent+' · 감속 전 '+max.toFixed(2)+'초까지 기록'}
}
for(const b of document.querySelectorAll('button'))b.onclick=()=>draw(b.dataset.k);
draw('J06');</script></html>'''
(here/'observer_report.html').write_text(s,encoding='utf-8')

