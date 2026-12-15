"""Rotate-and-search for an object, then (optionally) approach it (2026-11-11).

  "360도 돌면서 옷 안 걸려 있는 의자를 찾아 그 앞으로 가"
  "주변 둘러보면서 소화기 찾아서 가"     "오른쪽으로 돌면서 사람 찾아"
1. look at the current heading first (camera VLM presence -> grounding -> attribute check, visual_approach.locate);
2. if not found, turn in place in 45 deg steps (camera HFOV ~64 deg -> overlap) up to the requested sweep (default 360);
3. when found: approach with visual_approach.run (align, LiDAR/floor-contact range, stand-off),
   or, without a go-verb, just turn to face it.
Every motion is a gateway turn_angle / move_distance (LiDAR footprint gated); stop/cancel aborts between steps.
"""
import re,time

STEP_DEG=45.0
_SEARCH=re.compile(r'찾아|찾고|찾으면|찾자|찾기|둘러봐|둘러보고|살펴봐|살펴보고|search\s+for|look\s+for|find\b',re.I)
_LEAD=re.compile(r'^\s*(?:(?:\d+(?:\.\d+)?\s*도|한\s*바퀴|반\s*바퀴|제자리에서|천천히|왼쪽으로|오른쪽으로|왼쪽|오른쪽|좌로|우로|주변(?:을|에서|에)?|주위(?:를|에서|에)?|돌면서|회전하면서|돌아가며|둘러보면서|둘러보며|둘러보고|살펴보면서|살펴보며|스캔하면서)\s*)*')
_GO=re.compile(r'(?:앞|옆|근처|쪽|그곳|거기|그\s*앞)?\s*(?:으로|로|까지)?\s*(?:가|이동|접근|다가|전진|직진|와)|거기로|그쪽으로|앞까지|까지\s*[!.]?\s*$|go\b|approach|move\s+to|there\b',re.I)

def parse(text):
    """-> dict(target, side, sweep_deg, direction, approach, rest) or None when not a search command."""
    t=str(text).strip()
    if re.search(r'도크|도킹|충전기|dock',t,re.I):return None
    en=re.match(r'^\s*(?:please\s+)?(?:find|search\s+for|look\s+for)\s+(?:the\s+|a\s+)?([a-z][a-z ]{1,30}?)(?:\s+and\s+(go|approach|move)\b.*)?\s*$',t,re.I)
    if en and en.group(1).split()[-1] in ('and','then'):en=None
    if en:
        return {'target':en.group(1).strip().lower(),'side':None,'sweep_deg':360.0,'direction':'left','approach':bool(en.group(2)),'rest':None,'object_text':en.group(1).strip()}
    u=re.search(r'(?:이|가)?\s*(?:보일|나올|찾을|발견될|보이기\s*전)\s*때까지',t)
    if u:                                              # "소화기 보일 때까지 돌아" = search, no approach
        t=t[:u.start()]+'를 찾아'+t[u.end():]
    m=_SEARCH.search(t)
    if not m:return None
    head,tail=t[:m.start()],t[m.end():]
    if re.search(r'(?:가고|가서|돌고|하고|와서|이동해서|이동하고)\s',head):return None   # "1m 앞으로 가서 의자 찾아" -> clause sequencer
    obj=re.sub(r'\s*(?:을|를)\s*$','',_LEAD.sub('',head)).strip()
    obj=re.sub(r'\s*(?:어디\s*있어|어딨어)\s*\??\s*$','',obj).strip()
    obj=re.sub(r'\s*(?:좀|한번|빨리|얼른|어서)\s*$','',obj).strip()
    from visual_approach import _NOUN
    kn=list(re.finditer('('+_NOUN+')',obj))
    if kn and not re.search(r'(?:있는|없는|걸린|놓인|쓴|입은|올려진)\s*$',obj[:kn[-1].start()]) and re.search(r'있을\s*텐데|있을걸|있는데|있을\s*거',obj):
        obj=obj[:kn[-1].end()]                       # "여기 어딘가 노트북 있을 텐데" -> "...노트북"
    for _ in range(3):
        obj=re.sub(r'\s*(?:돌면서|회전하면서|둘러보면서|둘러보며|살펴보면서|주변(?:을|에서)?)\s*$','',obj).strip()
        obj=re.sub(r'\s*(?:이|가)?\s*(?:어딨는지|어디\s*있는지|있는지|있나|어디)\s*$','',obj).strip()
    if not obj:return None
    from visual_approach import parse_visual_goal
    g=parse_visual_goal(obj+'까지 가')
    if g is None:return None
    sweep=360.0
    d=re.search(r'(\d+(?:\.\d+)?)\s*도',head)
    if d:sweep=max(STEP_DEG,min(360.0,float(d.group(1))))
    elif re.search(r'반\s*바퀴',head):sweep=180.0
    direction='right' if re.search(r'오른|우측|우로|right',head) else 'left'
    tail=re.sub(r'^\s*(?:서|봐|보고|봐서|가지고|낸\s*다음|낸\s*뒤|면)?\s*,?\s*','',tail)
    tail=re.sub(r'^\s*(?:돌아|회전|돌려)\S*\s*','',tail)
    rest=None;approach=bool(_GO.search(tail))
    # "… 찾아 그 앞으로 가서 오른쪽으로 90도 돌아" -> approach, then the rest
    r=re.search(r'(?:가서|가고(?:\s*나서)?|이동해서|이동하고|접근해서|다가가서|도착하면|도착해서)\s*,?\s*(?:그\s*다음에?|그리고|거기서)?\s*,?\s*(.+)$',tail)
    if r:rest=r.group(1).strip();approach=True
    return {'target':g[0],'side':g[1],'sweep_deg':sweep,'direction':direction,'approach':approach,'rest':rest,'object_text':obj}

def run(goal,pipeline,progress=lambda s:None):
    """-> (found:bool, arrived:bool|None, log:list, moved:bool)."""
    import visual_approach as va
    target,side=goal['target'],goal['side']
    token=getattr(pipeline,'cancel_generation',0);log=[];moved=False
    desc=goal['object_text']
    def cancelled():return getattr(pipeline,'cancel_generation',0)!=token
    s=pipeline._request({'action':'status'},False)
    if not s.get('ok'):return False,None,['게이트웨이 상태 확인 실패: '+str(s.get('message'))],False
    if s.get('is_docked'):return False,None,['충전 도크에 결합돼 있습니다. 먼저 언도킹하세요.'],False
    turned=0.0;after=0.0;seen=None
    steps=int(round(goal['sweep_deg']/STEP_DEG))
    for i in range(steps+1):
        if cancelled():log.append('정지 요청으로 취소했습니다.');return False,None,log,moved
        progress(f'"{desc}" 찾는 중 … (회전 {turned:.0f}°/{goal["sweep_deg"]:.0f}°)')
        try:seen=va.locate(target,side,after=after)
        except Exception as e:seen=None;log.append(f'  {turned:.0f}°: 인식 오류 {e}')
        if seen:
            log.append(f'발견: {turned:.0f}° 회전 후 "{desc}" (방향 {seen["bearing_deg"]:+.0f}°'
                       +(f', {seen["distance_m"]:.2f}m' if seen.get('distance_m') is not None else '')
                       +(f', {seen["attr_note"]}' if seen.get('attr_note') else '')+')')
            break
        log.append(f'  {turned:.0f}°: 없음')
        if i==steps:break
        res=pipeline._request({'action':'turn_angle','direction':goal['direction'],'angle_deg':STEP_DEG,'speed':'slow'},True)
        if not res.get('ok') or res.get('status')!='done':
            log.append('회전 중단: '+str(res.get('message',res.get('status',''))));return False,None,log,moved
        moved=True;turned+=STEP_DEG;after=time.time()+0.2
    if not seen:
        log.append(f'{goal["sweep_deg"]:.0f}° 돌았지만 "{desc}"을(를) 찾지 못했습니다.');return False,None,log,moved
    if not goal['approach']:
        b=seen['bearing_deg']
        if abs(b)>va.ALIGN_DEG:
            res=pipeline._request({'action':'turn_angle','direction':'left' if b>0 else 'right','angle_deg':round(abs(b),1),'speed':'slow'},True)
            if res.get('ok') and res.get('status')=='done':moved=True;log.append(f'{target} 쪽으로 {abs(b):.0f}° 회전')
        return True,None,log,moved
    progress(log[-1]+'\n→ 접근 시작')
    arrived,alog=va.run('',(target,side),pipeline,progress)
    return True,arrived,log+alog,True
