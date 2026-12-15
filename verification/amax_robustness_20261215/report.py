"""Standalone Korean report including all attempts and synchronized time histories."""
from analyze import HERE,CASES,analyze
import json, math
from html import escape
from pathlib import Path

GRADE={'blocked':('호버 실패','#922445','#f9dce4'),'unconfirmed':('속도 우선 미확인','#884676','#f5e6f5'),'incomplete':('기준 미달','#804600','#fceada'),'pass':('통과','#006952','#daf1e8'),'degraded':('성능 저하','#856300','#fff0bc'),
       'protection':('조기 회복·보호','#92400e','#ffe4cd'),'fail':('실패','#9c2545','#fce1e6')}
def label(r):return '기준' if r['id']=='REF' else ('추력' if r['kt']!=1 else '전진비 축')+f" {r['kt']*r['kj']:.0%}"
def reason(r):
    text=' '.join(r['stop'])
    brake=' '.join(r['brake'])
    flags=[]
    if 'early height' in brake:
        ev=r['soft']
        if ev and abs(ev['h'])<5:flags.append('하강 속도' if ev['v']<0 else '상승 속도')
        elif ev:flags.append('고도 오차')
        else:flags.append('수직 상태')
    elif 'planned braking' in brake:flags.append('계획 감속')
    elif 'distance' in brake:flags.append('정지 거리')
    elif 'predicted' in brake:flags.append('예측 고도 여유')
    elif 'trial duration' in brake:flags.append('시험 시간')
    elif brake:flags.append(brake)
    if 'height/vertical-speed envelope' in text:
        h=r.get('hard')
        if h and abs(h['h'])<10:flags.append(('상승' if h['v']>0 else '하강')+' 속도 한계')
        else:flags.append('고도·수직속도 한계')
    elif 'controller fault 5' in text:flags.append('회복 시간 초과' if brake else '천이 시간 초과')
    elif 'controller fault 4' in text:flags.append('자세 한계')
    elif 'distance boundary' in text:flags.append('거리 한계')
    elif r['handover']:flags.append('정상 인계')
    elif text:flags.append(text)
    if r['route_ok'] and not r['reached']:flags.append('속도 우선 미확인')
    if r['px4_failsafe']:flags.append('PX4 보호 작동')
    return ' → '.join(flags)

def fmt(x,d=2):return '—' if x==None else f'{x:,.{d}f}'
def rng(a):return ' ~ '.join(fmt(x) for x in a)
def cell(r):
    name,fg,bg=GRADE[r['classification']]
    return f'<span class="pill" style="color:{fg};background:{bg}">{name}</span>'
def table(headers,rows):
    return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+v+'</th>' for v in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+v+'</td>' for v in row)+'</tr>' for row in rows)+'</tbody></table></div>'

def build(data,valid):
    result={r['id']:r for r in valid}
    n=len(valid)
    valid=[r for r in valid if r['classification']!='blocked']
    labels={r['id']:label(r) for r in valid}
    assert not data['missing']
    s='''<!doctype html><html lang="ko"><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>추력 예측 강건성 검증 | T022</title>
<style>
:root{color-scheme:light}*{box-sizing:border-box}body{margin:0;background:#f3f6f9;color:#142b41;font:15px/1.65 "Malgun Gothic",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1260px;margin:auto;padding:3vw}h1,h2,h3{letter-spacing:-.035em;margin:.5em 0}h1{font-size:clamp(25px,3vw,36px)}h2{font-size:23px}h3{font-size:16px}
header{border-top:5px solid #107668;padding-top:16px}small,footer{color:#486176}
section{background:white;border:1px solid #dce4ec;border-radius:16px;margin:18px 0;padding:20px 24px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(165px,1fr));gap:12px}.cards div{border-radius:12px;background:white;border:1px solid #dce4ec;padding:14px 20px}.cards b{display:block;font-size:27px;color:#173b5d}
.pill{font-weight:700;display:inline-block;padding:3px 9px;border-radius:6px;font-size:13px;white-space:nowrap}
table{border-collapse:collapse;min-width:100%;font-size:13px;white-space:nowrap}th,td{text-align:right;padding:8px;border-bottom:1px solid #e2eaf1}th{background:#edf3f8;color:#37566f}th:first-child,td:first-child{text-align:left}tr:hover{background:#f5f9fb}
.scroll{overflow:auto}button,select{font:inherit;border:1px solid #c4d5e3;color:#123854;background:white;border-radius:6px;padding:5px 9px;cursor:pointer}button:hover{background:#e0f4ef}.warning{background:#fff3dc;color:#73491b;padding:14px;border-left:4px solid #d8921c}.strip{display:grid;grid-template-columns:repeat(7,1fr);gap:7px;min-width:600px}.strip button{padding:10px 3px;border:0}.strip strong{display:block}.strip small{color:inherit}
svg{display:block;width:100%;cursor:crosshair}svg text{font-size:14px;fill:#496479}svg .grid{stroke:#e0e8ed}.plots{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(410px,100%),1fr));gap:18px}article{min-width:0}article p{font-size:13px;margin:2px 0}nav{position:sticky;top:0;background:white;display:flex;flex-wrap:wrap;align-items:center;gap:12px;padding:9px 0;border-bottom:1px solid #e1e8ee}input{flex:1;min-width:100px}
code{font:12px/1.6 monospace;word-break:break-all}summary{cursor:pointer;font-weight:bold}aside{color:#526b83;font-size:13px}a{color:#175c89}footer{margin:18px 0}
</style><main><header><small>2026.12.15 &nbsp; / &nbsp; PX4 SITL + Gazebo &nbsp; / &nbsp; T022 · AMAX 2826 KV700 · APC 9×6E·EP</small>
<h1>고정된 2D LUT 제어기의 강건성 검증</h1><p>13개 조건에서 동일한 제어기와 PX4를 실행했다. 호버 50 m에서 Offboard로 진입하고 추력 명령 0.85, 계획 감속 지점 1,700 m, 전진 거리 한계 2,000 m를 적용했다.</p></header>'''
    s+='<div class="cards">'
    for title,count in [('Offboard 진입',len(valid)),('천이 100% 기록',sum(r['progress']>=1 for r in valid)),('속도 우선 진입',sum(r['priority_s'] is not None for r in valid)),('계획 감속·정상 인계',sum(r['normal_stop'] and 'planned braking distance reached' in r['brake'] for r in valid)),('기존 자동 검사 통과',sum(r['auto_pass'] for r in valid)),('우수 기준까지 충족',sum(r['classification']=='pass' for r in valid))]:
        s+=f'<div>{title}<b>{count} / {n}</b></div>'
    s+='</div>'
    s+=f'''<p class="warning">Offboard 중 한 개 이상의 모터가 16,667 rpm을 넘은 조건은 진입한 {len(valid)}개 중 {sum(r['above_s']>0 for r in valid)}개다. 최대 기록은 {max(r['peak_rpm'] for r in valid):,.0f} rpm이다. 이 기준은 경고에만 사용했다. 시험 통과는 실제 기체의 안전 운용을 보증하지 않는다.</p>'''
    s+='''<section><h2>핵심 결과</h2>
    <p>기준, 추력 90%, 추력 110%는 천이 우수 기준과 경로 조건을 모두 충족했다. 전진비 축 90%와 110%도 계획된 경로를 마쳤지만, 각각 속도 우선 진입이 늦었거나 진입 기록을 확인할 수 없었다.</p>
    <p><b>전진비 축 120%와 130%에서는 고도 편차가 10 m에 도달하기 전에 상승속도가 3 m/s를 먼저 넘었다.</b> 두 조건은 고속에서 Hold로 넘어갔다. 최대 상승은 인계 이후에 나타났다. 반대로 추력 70%에서는 하강 중 고도 편차가 10 m를 먼저 넘었다. 동일한 종료 메시지가 두 가지 원인을 포함한다.</p>'''
    s+=table(['조건','회복 요청 s','한계 처음 관측 s','당시 고도 편차 m','당시 상승속도 m/s','Hold 진입 s','진입 당시 속도 m/s','전체 고도 범위 m'],
        [[label(r),fmt(r['recovery_s']),fmt(r['hard']['t']),fmt(r['hard']['h']),fmt(r['hard']['v'],3),fmt(r['hold_s']),fmt(r['hold_speed']),rng(r['full_height'])] for r in valid if r['hard']])
    s+='''<p><small>조기 회복은 고도 편차 5 m 또는 수직속도 1 m/s, 제어 중단은 10 m 또는 3 m/s를 각각 절댓값으로 초과하면 요청한다. 위 시각은 ULog와 제어기 로그에서 각각 관측한 값이다. 같은 현상이 실제 비행의 원인인지는 이번 시험만으로 확정할 수 없다.</small></p></section>'''
    s+='<section><h2>요인별 판정</h2><p>각 조건을 선택하면 아래 시간 이력에서 기준 시험과 비교할 수 있다. 두 요인을 동시에 바꾼 조건은 시험하지 않았다.</p>'
    for group,title in [('T','추력 크기 Kₜ'),('J','전진비 축 Kⱼ')]:
        s+=f'<h3>{title}</h3><div class="scroll"><div class="strip">'
        for i in range(1,8):
            k=group+'0'+str(i) if i!=4 else 'REF'
            r=result[k];name,fg,bg=GRADE[r['classification']]
            if r['classification']=='blocked':
                s+=f'<button onclick="document.getElementById(&quot;preflight&quot;).scrollIntoView()" style="background:{bg};color:{fg}"><small>{60+10*i}% · {k}</small><strong>{name}</strong>진입 전</button>'
                continue
            s+=f'<button data-test="{k}" style="background:{bg};color:{fg}"><small>{60+10*i}% · {k}</small><strong>{name}</strong>{r["progress"]:.0%} 천이</button>'
        s+='</div></div>'
    s+='<p><small>Kₜ는 전체 추력계수 크기를 바꾸며, Kⱼ는 정지 추력을 유지한 채 전진비 축을 늘리거나 줄인다. 100% 기준 시험은 두 줄이 공유한다.</small></p></section>'
    if data['preflight']:
        s+='<section id="preflight"><h2>Offboard 진입 전 호버 실패</h2><p>PX4가 50 m 이륙 후 Hold 상태에서 최소 추력 명령까지 낮춰도 계속 상승해 시험 시작 조건을 충족하지 못했다. 기존 70초 제한과 PX4 설정은 유지했다. 해당 실행에서는 2D LUT 제어기가 비행을 제어하지 않았다.</p>'
        s+=table(['조건','실행 폴더','마지막 15초 고도 m','상승속도 m/s','마지막 10초 추력 명령','MPC_THR_MIN','안정 표본 수'],[[label(result[k]),p['run'],rng(p['last15_height']),rng(p['last15_v']),rng(p['last10_command']),fmt(p['MPC_THR_MIN']),str(p['stable_samples'])] for k in sorted(data['preflight']) for p in data['preflight'][k]])
        s+='</section>'
    s+='<section><h2>Offboard 진입 후 비행 결과</h2>'
    s+=table(['조건','판정','천이','0.85 도달 s','속도 우선 s','최고 km/h','고도 편차 m','정지 m','최대 전진 m','감속 및 종료 사유'],
             [[f'<button data-test="{r["id"]}">{label(r)}</button>',cell(r),f"{r['progress']:.1%}",fmt(r['target_s']),fmt(r['priority_s']),fmt(r['max_kmh'],1),rng(r['full_height']),fmt(r['stop_m'],1),fmt(r['max_forward'],1),escape(reason(r))] for r in valid])
    s+='<p><small>고도 편차는 진입 기준이며 Hold 전환 후 31초 관찰을 포함한다. 최고 속도는 수평속도다. 정지 위치는 Hold 이후 수평속도 0.1 m/s 이하를 1초 유지한 지점이다. 천이 진행률과 속도 우선 진입 시각은 약 1 Hz 제어기 진단값이다.</small></p></section>'
    s+='<section id="trace"><h2>시간 이력 비교</h2><nav><select id="test" aria-label="조건">'+''.join(f'<option value="{k}">{v}</option>' for k,v in labels.items())+'''</select><select id="window" aria-label="구간"><option value="15">처음 15초</option><option value="45">처음 45초</option><option value="0">전체</option></select><input type="range" aria-label="시간" id="tick" min="0" step="1" value="50"><strong id="time"></strong></nav>
    <p><b style="color:#007367">━ 선택 조건</b> &nbsp; <b style="color:#697ea9">┄ 기준</b> &nbsp; <span style="color:#aa6320">┊ 감속 시작</span> &nbsp; ┊ Offboard 종료</p>
    <aside id="info"></aside><div id="plots" class="plots"></div>
    <small>Offboard 진입을 0초로 정렬했다. 각 선은 0.1초 간격으로 보간했고 표는 원본 로그를 사용했다. 회색 세로선 이후는 PX4가 제어한다. 진단 로그의 감속 시각과 ULog는 서로 다른 시계를 사용하므로 근소한 시간 차이가 있을 수 있다. 그래프 위에서 마우스를 움직이거나 슬라이더를 조작하면 같은 시각의 값이 표시된다.</small></section>'''
    s+='<section><h2>천이 중 고도와 수직속도</h2>'
    s+=table(['조건','천이 판정','완료 s','고도 편차 m','상승속도 m/s','첫 10초 고도 m','감속 시작 s','감속 시작 m','인계 속도 m/s','인계 고도 편차 m'],
        [[label(r),dict(good='우수',degraded='허용',fail='미충족')[r['transition_grade']],fmt(r['complete_s']),rng(r['transition_height']),rng(r['transition_vup']),rng(r['first10_height']),fmt(r['recovery_s']),fmt(r['recovery_m'],1),fmt(r['hold_speed']),fmt(r['hold_height'])] for r in valid])
    s+='''<p><small>천이 관찰 구간은 진입부터 속도 우선 모드가 처음 기록된 시점까지다. 진입하지 못한 경우 감속 시작 또는 Offboard 종료까지 집계했다. 상승속도의 양수는 상승, 음수는 하강을 뜻한다. 완료 시각은 진행률 100%가 처음 기록된 시점이다. 속도 우선 모드에 들어가려면 추가로 추력 해가 유효하며 자세 오차 1.5° 이내, 고도 오차 0.25 m 이내, 수직속도 0.15 m/s 이내, 보상 추력과 직전 명령의 목표 오차 각각 0.015 이내가 1초간 이어져야 한다. 짧은 모드 전환은 약 1 Hz 진단 기록에서 누락될 수 있다. 인계 값은 Offboard를 벗어난 시점의 추정값이다.</small></p></section>'''
    s+='<section><h2>감속과 Hold 인계</h2>'
    s+=table(['조건','감속 진입 s','Offboard 종료 s','종료시 속도 m/s','종료시 고도 편차 m','최종 속도 m/s','최종 고도 편차 m','정지 확인','자동 검사'],
        [[label(r),fmt(r['recovery_s']),fmt(r['hold_s']),fmt(r['hold_speed']),fmt(r['hold_height']),fmt(r['final_speed']),fmt(r['final_height']),'확인' if r['stop_m'] is not None else '미확인','통과' if r['auto_pass'] else '실패'] for r in valid])
    s+='''<p><small>기존 제어기는 회복 시 고도 오차 0.3 m 미만, 수직속도 0.2 m/s 미만, 수평속도 0.5 m/s 미만 등 인계 조건을 2초 동안 유지해야 정상 인계한다. 회복 시간 제한은 70초다. 최종 값은 인계 후 약 31초에 측정했다. 정지 미확인은 이 관찰 시간 안에 정지 조건을 충족하지 못했다는 뜻이다.</small></p></section>'''
    s+='<section><h2>모터와 제어기 진단</h2>'
    s+=table(['조건','최고 rpm','경고 초과 s','초과 비율','최대 추력 명령','피치 °','수직 외란 추정 범위','외란 추정 고정','천이 일시정지','조정 제한','최소 조정 계수'],
        [[label(r),fmt(r['peak_rpm'],0),fmt(r['above_s']),f"{r['above_share']:.1%}",fmt(r['peak_command'],3),rng(r['pitch_range']),rng(r['dob_range']),f"{r['dob_frozen']:.0f}/{r['total_samples']}",f"{r['paused']:.0f}/{r['active_samples']}",f"{r['coord_limited']:.0f}/{r['active_samples']}",fmt(r['min_coord'],3)] for r in valid])
    s+='''<p><small>회전수는 Gazebo에서 계산한 네 모터 중 최댓값이다. 초과 시간은 한 개 이상이 경고 회전수를 넘은 Offboard 구간의 합계다. 외란 관측기 고정은 능동 제어와 회복 구간을 포함한다. 천이 일시정지와 조정 제한은 능동 제어 구간에서 집계했다. 분수는 해당 상태가 기록된 진단 표본 수와 전체 표본 수다.</small></p></section>'''
    s+='''<section><h2>판정 기준과 범위</h2>
    <ul><li>천이 우수는 진행률 100%까지 10초 이내, 고도 편차 절댓값 1 m 이하, 수직속도 절댓값 1 m/s 이하를 모두 충족한 경우다. 허용 기준은 각각 15초, 3 m, 2 m/s다. 두 등급 모두 추력 명령 0.85 도달과 속도 우선 모드 진입이 필요하다.</li>
    <li>통과는 천이 우수, 기존 자동 검사 통과, 계획 감속, 정상 Hold 인계, 전진 2 km 미만을 모두 충족한 조건이다. 같은 경로 조건에서 천이가 허용 등급인 경우 성능 저하로 분류했다. 계획된 경로를 완료했어도 속도 우선 기록이 없으면 미확인으로 표시한다. 천이 허용 기준을 넘긴 경우는 기준 미달이다. 조기 회복과 보호 동작은 경로 완료와 구별했다. 제어기 고장, PX4 페일세이프, 거리 한계 도달 또는 Hold 인계 실패는 실패로 판정했다.</li>
    <li>Offboard 진입 조건마다 유효 시험 1회로 집계했다. 호버 실패는 별도로 기록했다. 비율 사이의 임계점, 두 오차의 동시 발생, 바람, 다른 중량과 배터리 상태, 실기 성능은 확인하지 않았다. 통과 횟수는 성공 확률이 아니다.</li></ul>
    <details><summary>시험 구성과 재현 정보</summary><p>동일한 2D LUT 추력 예측기와 설정을 고정했다. Gazebo의 네 모터에 Cₜ(J) = Kₜ × Cₜ₀(J / Kⱼ)를 적용하고 동력계수 Cₚ(J)는 그대로 유지했다. Kⱼ가 작을수록 전진비가 증가할 때 추력이 더 빨리 감소한다. 모터 로그의 계수를 원 곡선에서 다시 계산해 대조했다.</p>'''
    s+=f"<p>Offboard 진입 조건의 모터 표본 {sum(r['plugin_samples'] for r in valid):,}개에서 Cₜ 최대 절대 오차 {max(r['ct_error'] for r in valid):.2e}, Cₚ 최대 절대 오차 {max(r['cp_error'] for r in valid):.2e}.</p>"
    for k in ('controller_sha256','controller_yaml_sha256','PX4_sha256'):
        s+=f'<code>{k} &nbsp; {data[k]}</code><br>'
    s+='<p>원본 위치 &nbsp; <code>sitl/runs/</code></p>'
    s+=table(['조건','실행 폴더','기존 자동 검사 미충족 항목','원본 종료 기록'],[[label(r),r['run'],escape(', '.join(r['checks_failed']) or '없음'),escape(' / '.join(r['brake']+r['stop']))] for r in valid])
    s+='</details>'
    s+=f'''<details><summary>집계 제외 기록 {len(data["excluded"])}건</summary><p>병렬 실행은 시간 지연과 초기화 문제가 있어 전체 묶음을 제외했다. 단독 실행 중 제어 주기나 피드백 오류, 초기화 또는 시험 도구 오류가 발생한 경우 별도 기록하고 재시도했다. 이 문제는 실시간 실행 신뢰성 평가에 별도로 고려해야 한다.</p>'''
    s+=table(['조건','실행 폴더','제외 사유','기록'],[[r['id'],r['run'],escape(r['excluded']),escape(r['detail'])] for r in data['excluded']])
    for r in data['post_hold_timeouts']:
        s+=f"<p>{label(r)}의 별도 실행 {r['run']}은 감속 시작 {fmt(r['recovery_s'])}초, Hold 인계 {fmt(r['hold_s'])}초, 센서 시간 초과에 따른 PX4 페일세이프 {fmt(r['px4_failsafe_s'])}초를 기록했다. 기존 자동 검사는 실패했고, 원래 결과는 별도 보관했다.</p>"
    s+='</details></section><footer>PX4_velocity &nbsp; / &nbsp; SITL &nbsp; / &nbsp; <a href="summary.csv">CSV</a> &nbsp; · &nbsp; <a href="summary.json">JSON</a></footer></main>'
    chart={k:{'label':labels[k],'b':r['recovery_s'],'end':r['hold_s'],'why':reason(r),**r['series']} for k,r in result.items() if 'series' in r}
    s+='<script>const data='+json.dumps(chart,ensure_ascii=False,separators=(',',':')).replace('</','<\\/')+';\n'
    s+='''
const el=id=>document.getElementById(id),sel=el('test'),win=el('window'),tick=el('tick');
const fields=[['h','고도 편차','m',2],['up','상승속도','m/s',2],['command','추력 명령','',3],['pitch','피치','°',1],['speed','수평속도','km/h',1],['x','전진 거리','m',1],['rpm','모터 최고 회전수','rpm',0]];
const ref=data.REF;let c,limit;
function line(x1,y1,x2,y2,attr){return '<line x1="'+x1+'" y1="'+y1+'" x2="'+x2+'" y2="'+y2+'" '+attr+'/>'}
function show(){
  const i=Number(tick.value);el('time').textContent=(i/10).toFixed(1)+' s';
  fields.forEach(([k,name,u,d])=>{
    const value=r=>r[k][i]===undefined?'—':r[k][i].toFixed(d)+' '+u;
    el('v'+k).textContent='선택 '+value(c)+'　 기준 '+value(ref);
    el('l'+k).setAttribute('transform','translate('+(67+409*i/(limit*10))+' 0)');
  })
}
function draw(){
 c=data[sel.value];limit=Number(win.value)||Math.ceil(Math.max(c.t.length,ref.t.length)/100)*10;
 tick.max=10*limit;tick.value=Math.min(tick.value,tick.max);
 el('info').textContent=c.label+' · '+c.why+' · Offboard 종료 '+c.end.toFixed(2)+'초';
 el('plots').innerHTML=fields.map(([k,name,u,d])=>{
   const cut=r=>r[k].slice(0,10*limit+1),values=cut(c).concat(cut(ref));
   let a=Math.min(0,...values),b=Math.max(0,...values),pad=(b-a||1)*.085;a-=pad;b+=pad;
   const X=t=>67+409*t/limit,Y=y=>178-158*(y-a)/(b-a);
   const axis=(x,y,txt,anchor)=>'<text x="'+x+'" y="'+y+'" text-anchor="'+anchor+'">'+txt+'</text>';
   let svg='';
   for(let j=0;j<=4;j++){
     let h=a+(b-a)*j/4,w=limit*j/4;
     svg+=line(67,Y(h),476,Y(h),'class="grid"')+axis(60,Y(h)+5,h.toFixed(Math.min(2,d)),'end')+axis(X(w),200,Number(w.toFixed(2)),'middle');
   }
   svg+=line(67,Y(0),476,Y(0),'stroke="#b1c4d2"');
   for(let [t,col] of [[c.b,'#bc7c38'],[c.end,'#556477']])if(t!=null&&t<=limit)svg+=line(X(t),20,X(t),178,'stroke="'+col+'" stroke-dasharray="3 3"');
   const curve=(r,attr)=>'<polyline fill="none" stroke-width="2.4" '+attr+' points="'+cut(r).map((v,i)=>X(i/10).toFixed(2)+','+Y(v).toFixed(2)).join(' ')+'"/>';
   svg+=curve(ref,'stroke="#697ea9" stroke-dasharray="5 4"')+curve(c,'stroke="#007367"')+line(0,20,0,178,'id="l'+k+'" stroke="#152c3f"');
   return '<article><h3>'+name+(u?' ('+u+')':'')+'</h3><p id="v'+k+'"></p><svg viewBox="0 0 500 213">'+svg+'</svg></article>';
 }).join('');
 document.querySelectorAll('svg').forEach(svg=>svg.onpointermove=e=>{
   const box=svg.getBoundingClientRect();tick.value=Math.round(((e.clientX-box.left)*500/box.width-67)/409*limit*10);show()
 });show();
}
sel.onchange=win.onchange=draw;tick.oninput=show;
document.querySelectorAll('[data-test]').forEach(btn=>btn.onclick=()=>{sel.value=btn.dataset.test;draw();el('trace').scrollIntoView()});
sel.value="T03";draw();
</script></html>'''
    (HERE/'report.html').write_text(s,encoding='utf-8')

if __name__=='__main__':build(*analyze())

