"""Negation and conditional chat commands, evaluated against real sensors (2026-11-10).

  "앞으로 가지 마"                         -> stop (no motion)
  "앞으로 가지 말고 뒤로 1초"               -> "뒤로 1초"
  "앞이 비어 있으면 앞으로 2초 가"          -> LiDAR check, then run or skip
  "앞에 장애물 있으면 오른쪽으로 90도 돌고 아니면 앞으로 1m"
  "의자가 보이면 의자 향해 가"              -> camera (VLM yes/no) check
  "배터리 30% 이상이면 언도킹"              -> gateway battery
Conditions are checked once, right before the chosen branch runs; every motion
segment of the branch is still LiDAR-gated by the robot gateway.
"""
import re

NEG=re.compile(r'(?:가|돌|움직이|이동하|전진하|후진하|회전하|하|나가|오)지\s*(?:마|말아|마라|말|않)|don\'?t\s+(?:go|move|turn)|do\s+not\s+(?:go|move|turn)|never\s+(?:go|move)',re.I)
BUT=re.compile(r'(?:지\s*말고|지\s*않고|대신(?:에)?|instead(?:\s+of)?)\s*,?\s*(.+)$',re.I)
COND=re.compile(r'^\s*(?:만약(?:에)?\s*)?(.+?(?:있으|없으|비었으|비어\s*있으|보이|안\s*보이|막히|막혀\s*있으|가까우|멀|이상이|이하이|이상|이하|미만이|미만|초과|이내|넘으|크|작으|충분하|부족하|낮으|높으|적으|많으|끝났으|다\s*찼으|열려\s*있으|닫혀\s*있으))면\s*,?\s*(.+?)'
                 r'(?:\s*,?\s*(?:아니면|안\s*그러면|그렇지\s*않으면|그게\s*아니면|안\s*보이면|못\s*찾으면|없으면)\s*,?\s*(.+))?\s*$')
COND_EN=re.compile(r'^\s*if\s+(.+?)\s*,?\s*(?:then\s+)?(go|move|turn|drive|undock|dock|stop|back|forward|rotate)(.*?)(?:\s*,?\s*(?:otherwise|else)\s*,?\s*(.+))?\s*$',re.I)

class Unsupported(ValueError):pass

def preprocess(text):
    """('stop',why) | ('text',new_text) | ('cond',cond,then,else) | None."""
    t=str(text).strip()
    m=COND.match(t)
    if m:return ('cond',m.group(1).strip(),m.group(2).strip(),(m.group(3) or '').strip() or None)
    m=COND_EN.match(t)
    if m:return ('cond',m.group(1).strip(),(m.group(2)+m.group(3)).strip(),(m.group(4) or '').strip() or None)
    if NEG.search(t):
        b=BUT.search(t)
        if b and b.group(1).strip():return ('text',b.group(1).strip())
        rest=NEG.sub(' ',t)
        if re.search(r'\d|그리고|하고|then',rest):
            raise Unsupported('부정과 다른 동작이 섞여 있습니다. "~하지 말고 ~해"처럼 입력하세요.')
        return ('stop','부정 명령이라 이동하지 않고 정지 상태를 유지합니다.')
    return None

SECTOR_WORDS=(('뒤',r'뒤|후방|behind|back'),('왼쪽',r'왼|좌측|left'),('오른쪽',r'오른|우측|right'),('정면',r'앞|정면|전방|front|ahead'))

def evaluate(cond,pipeline,status=None):
    """Return (bool, explanation). Raises Unsupported when the condition cannot be measured."""
    c=str(cond).lower()
    status=status or pipeline._request({'action':'status'},False)
    # battery
    b=re.search(r'배터리|battery|충전\s*(?:끝|다\s*됐|완료)',c)
    if b:
        n=re.search(r'(\d+(?:\.\d+)?)\s*%?',c);pct=status.get('battery_percent')
        if pct is None:raise Unsupported('배터리 값을 확인할 수 없습니다.')
        if not n:   # 2026-11-11: "배터리 부족하면" (<=20 %), "배터리 충분하면/다 찼으면" (>=80 / >=95 %)
            if re.search(r'부족|낮|없|적|low',c):th,ge=20.0,False
            elif re.search(r'다\s*찼|가득|full|끝',c):th,ge=95.0,True
            elif re.search(r'충분|많|높|enough|high',c):th,ge=50.0,True
            else:raise Unsupported('배터리 조건 값을 확인할 수 없습니다.')
        else:th=float(n.group(1));ge=not re.search(r'이하|미만|작|below|under|less',c)
        ok=pct>=th if ge else pct<=th
        return ok,f'배터리 {pct:.0f}% {"≥" if ge else "≤"} {th:.0f}% → {"참" if ok else "거짓"}'
    # spatial (LiDAR)
    if re.search(r'장애물|막|비어|비었|빈|공간|뚫|가까|멀|obstacle|blocked|clear|free|\d+(?:\.\d+)?\s*(?:m|cm|미터|센티)',c):
        import lidar_fusion as lf
        s=lf.sectors()
        name=next((k for k,pat in SECTOR_WORDS if re.search(pat,c)),'정면')
        d=s.get('왼쪽' if name=='왼쪽' else '오른쪽' if name=='오른쪽' else name)
        if name in ('왼쪽','오른쪽'):
            d=min(v for v in (s.get(name),s.get(name+' 앞')) if v is not None) if any(s.get(k) is not None for k in (name,name+' 앞')) else None
        lim={'정면':lf.FORWARD_LIMIT,'뒤':lf.BACK_LIMIT}.get(name,lf.TURN_LIMIT)
        n=re.search(r'(\d+(?:\.\d+)?)\s*(cm|센티|m|미터)',c)
        if n:lim=float(n.group(1))/(100 if n.group(2) in ('cm','센티') else 1)
        clear=(d is None) or d>lim       # nothing within LiDAR range = clear
        if not n and name in ('정면','뒤'):  # default rule = same footprint check as the gateway
            clear,g=lf.can_move('forward' if name=='정면' else 'back');d=None if not __import__('math').isfinite(g) else round(g+lf.ROBOT_RADIUS,2)
        if re.search(r'비어|비었|빈|없|뚫|멀|clear|free|no\s+obstacle|이상',c):want=True
        elif re.search(r'막|있|가까|blocked|obstacle|이내|이하',c):want=False
        else:raise Unsupported('공간 조건(비어 있음/막혀 있음)을 해석하지 못했습니다.')
        ok=clear==want
        dtxt='반사 없음' if d is None else f'{d:.2f}m'
        return ok,f'LiDAR {name} {dtxt} (기준 {lim:.2f}m) → {"비어 있음" if clear else "막혀 있음"} → 조건 {"참" if ok else "거짓"}'
    # visual (camera VLM)
    if re.search(r'보이|있|없|visible|see|there\s+is',c):
        from visual_approach import OBJECTS,_translate,locate_presence
        noun=next((v for k,v in sorted(OBJECTS.items(),key=lambda kv:-len(kv[0])) if k in c),None)
        if noun is None:
            g=re.match(r'\s*([가-힣A-Za-z ]{1,20}?)\s*(?:이|가|은|는)?\s*(?:안\s*)?(?:보이|있|없)',c)
            if not g:raise Unsupported('카메라 조건의 물체를 찾지 못했습니다.')
            noun=_translate(g.group(1).strip())
        seen=locate_presence(noun)
        want=not re.search(r'없|안\s*보이|not|no\s',c)
        ok=seen==want
        return ok,f'카메라: {noun} {"보임" if seen else "안 보임"} → 조건 {"참" if ok else "거짓"}'
    raise Unsupported('조건을 센서로 확인할 수 없습니다: "'+cond+'"')
