"""Deterministic multi-clause chat command parser + evidence check for VLM plans (2026-11-10).

Korean/English, e.g. "앞으로 1초 가고 왼쪽으로 90도 돌아", "우로 30도", "go forward 2 seconds then turn left".
Returns gateway primitives only (forward/back/left/right duration, turn_angle, undock, dock, stop, set_speed).
"""
import re

NUM_WORDS={'반':0.5,'한':1,'일':1,'두':2,'이':2,'세':3,'삼':3,'one':1,'two':2,'three':3,'half a':0.5,'a half':0.5}
SPLIT=re.compile(r'\s*(?:⏎|/|그리고|그 ?다음(?:에)?|다음에|그런 ?다음|한 ?뒤(?:에)?|한 ?후(?:에)?|후에|(?<=\s)후(?=\s)|,|\band then\b|\bthen\b|\band\b|→|->)\s*',re.I)
VERB_END=re.compile(r'(가고|하고|돌고|가서|와서|돌아서|돌려서|고서|나와서|나오고|꺾고|틀고|돌리고|꺾어서|틀어서|갔다가|갔다|빠지고|빠져서|빠졌다가|풀고|해제하고|도킹해서|언도킹해서|도킹하고|언도킹하고|멈추고|멈춰서|서서|물러나고|물러나서|물러났다가|비켜주고|비키고|비켜서)\s+')
SEC=re.compile(r'(\d+(?:\.\d+)?|반|한|두|세|one|two|three)\s*(?:초|seconds?|secs?|s\b)',re.I)
DEG=re.compile(r'(\d+(?:\.\d+)?)\s*(?:도(?!킹)|degrees?|deg\b|°)',re.I)   # 2026-11-11: "10도돌아" (no space) too
LEFT=('왼','좌','left')
RIGHT=('오른','우로','우측','우회전','우향','right',' 우 ')
FWD=('앞','전진','직진','forward','ahead','straight')
BACK=('뒤로','후진','후방','물러','후퇴','빠지','빠져','back','backward','reverse')
TURN=('회전','돌','꺾','틀어','틀고','turn','rotate','spin','방향')
SLOW=('느리게','천천히','slow','살살')
FAST=('빠르게','빨리','fast','quick')

DIST=re.compile(r'(\d+(?:\.\d+)?)\s*(cm|센티(?:미터)?|m\b|미터|meters?|metres?)',re.I)
CONT=re.compile(r'계속|멈출\s*때까지|멈추라고\s*할\s*때까지|정지(?:하라고\s*할|할)?\s*때까지|until\s+(?:i\s+say\s+)?stop|keep\s+(?:going|moving)',re.I)
MAX_TOTAL_S,MAX_TOTAL_DEG,MAX_TOTAL_M,CHUNK_M=15.0,720.0,10.0,3.0   # 2026-11-11: up to 10 m as <=3 m LiDAR-gated segments

DEFAULT_MOVE_M,DEFAULT_LITTLE_M,DEFAULT_LITTLE_DEG=0.30,0.20,30.0

class ParseError(ValueError):pass

# 2026-11-11 normalisation (shared with command_pipeline): Korean number words, clockwise, "1미터 50".
_KD={'일':1,'이':2,'삼':3,'사':4,'오':5,'육':6,'칠':7,'팔':8,'구':9}
def _kor_num(w):
    if w=='반':return 0.5
    total=0;cur=0
    for ch in w:
        if ch in _KD:cur=_KD[ch]
        elif ch=='십':total+=(cur or 1)*10;cur=0
        elif ch=='백':total+=(cur or 1)*100;cur=0
    return total+cur
_UNIT=r'(?=\s*(?:미터|m\b|센티|cm|도(?!킹)|초))'
def normalize(text):
    t=str(text)
    t=re.sub(r'(?<![가-힣])([일이삼사오육칠팔구십백]{1,4}|반)'+_UNIT,lambda m:('%g'%_kor_num(m.group(1))),t)
    t=re.sub(r'반\s*시계\s*방향(?:으로)?|반시계(?:로)?','왼쪽으로',t)
    t=re.sub(r'시계\s*방향(?:으로)?','오른쪽으로',t)
    t=re.sub(r'(\d+)\s*(?:미터|m)\s*(\d{1,2})\s*(?:센티(?:미터)?|cm)?(?![\d.]|\s*(?:초|도))',lambda m:'%gm'%(int(m.group(1))+int(m.group(2))/100),t)
    t=re.sub(r'돌고\s*와(?:줘|봐)?\b','돌아',t)
    t=re.sub(r'(\d+)\s*(미터|m)\s*반(?![가-힣])',lambda m:'%gm'%(int(m.group(1))+0.5),t)
    t=re.sub(r'(\d+)\s*초\s*반',lambda m:'%g초'%(int(m.group(1))+0.5),t)
    t=re.sub(r'\b(turn|spin|rotate)\s+(left\s+|right\s+)?(\d+)(?!\s*(?:deg|°|도|\d))',r'\1 \2\3 degrees',t,flags=re.I)
    return t

_REP=re.compile(r'(두|세|네|다섯|[2-5])\s*번(?:씩)?')
_REPN={'두':2,'세':3,'네':4,'다섯':5}
_ROUND=re.compile(r'(?:갔다가?|갔다)\s*(?:다시\s*)?(?:돌아\s*와|돌아\s*오|와|오)\w*')
_SQUARE=re.compile(r'(\d+(?:\.\d+)?)\s*(?:m|미터)\s*(?:짜리\s*)?(?:정사각형|사각형|네모)')

def _num(tok):
    tok=tok.lower()
    return float(NUM_WORDS.get(tok,tok))

def _has(t,words):return any(w in t for w in words)

# 2026-11-11: every word of a clause must be a known motion word; otherwise the clause goes to the VLM
# rewriter instead of silently running a default move ("회의실로 가" was 0.3 m forward, "앞에 뭐 있어?" too).
_KNOWN=re.compile(r'''\d+(?:\.\d+)?\s*(?:cm|센티(?:미터)?|m\b|미터|meters?|metres?|초|seconds?|secs?|s\b|도|degrees?|deg|°|%)?
 |앞쪽으로|앞으로|앞|뒤쪽으로|뒤로|뒤|왼쪽으로|오른쪽으로|왼쪽|오른쪽|왼편|오른편|좌측으로|우측으로|좌측|우측|좌로|우로|좌회전|우회전|정면으로|직진|전진|후진|후방|쭉|계속
 |반\s*바퀴|한\s*바퀴|바퀴|직각으로|직각|유턴|u\s*턴|뒤돌아|제자리에서|제자리|방향으로|방향
 |언도킹|도킹\s*해제|도킹|도크에서|도크로|도크|충전기에서|충전기로|충전기에|충전기|충전소|충전대|충전|집으로|집에|나와|빠져나와|빠져|나가|벗어나|그만|끝
 |정지|멈춰|멈춰줘|멈춰라|멈춤|멈추고|스톱|서
 |조금만|조금|살짝만|살짝|약간|슬슬|한\s*발짝|발짝|한\s*걸음|걸음|고개|몸|밀고|천천히|느리게|빠르게|빨리|살살|만|더|좀|한번|한\s*번|다시|이제|지금|바로|그냥|일단|먼저|자|어서|한|두|세|번|씩
 |가줘|가줄래|가봐|가볼래|가라|가자|가요|가세요|가|갈래|이동해줘|이동해|이동|움직여|움직이고|돌아줘|돌아봐|돌아라|돌아|돌려줘|돌려|돌고|돌기|돌자|회전해줘|회전해|회전|꺾어|꺾고|틀어|틀고
 |동안|하러|빠졌다가|빠졌다|물러났다가|풀고|풀어줘|풀어|해제|내려와|가만히\s*있어|가만히|거기서|거기에서|그\s*다음에?|또|그리고|이어서|계속해서|갔다가|갔다|빠지고|빠져|빠지|물러나고|물러나|물러서|물러|후퇴|비켜주고|가고|하고|돌고|가서|와서|꺾고|틀고|고|해줘|해봐|해라|해|하자|줘|봐|와|빼|빼줘|가고|가서|와서|돌아서|고서|후|다음|모드|으로|로|에서|에|를|을|만큼|정도|쯤|약|대략|다|요|요\.|!|\.|\?|~|,
 |go|move|drive|forward|backward|back|reverse|ahead|straight|left|right|turn|rotate|spin|around|the|a|by|for|and|then|please|meters?|metres?|seconds?|degrees?|cm|stop|halt|dock|undock|slow|slowly|fast|quickly|to|step|steps|little|bit|slightly''',re.X|re.I)
def _residue(c):
    t=re.sub(r'가만히\s*있어|가만히|가만있어',' ',' '+c.lower()+' ')
    t=_KNOWN.sub(' ',t)
    return ' '.join(w for w in t.split() if re.search(r'[가-힣]{1,}|[a-z]{2,}',w))

def parse_clause(c,speed):
    step,speed2=_parse_clause_raw(c,speed)
    if step is not None and step['action'] in ('dock','undock','stop'):
        t=' '+c.lower()+' '
        if DIST.search(t) or DEG.search(t) or SEC.search(t) or _has(t,LEFT) or _has(t,RIGHT) or _has(t,FWD) or re.search(r'뒤로|후진',t):
            raise ParseError('한 구절에 '+{'dock':'도킹','undock':'언도킹','stop':'정지'}[step['action']]+'과 이동이 같이 있습니다: "'+c.strip()+'"')   # never drop the move silently
    if step is not None:
        r=_residue(c)
        if r:raise ParseError('모르는 표현이 있어 기본 동작으로 실행하지 않았습니다: "'+r+'"')
    return step,speed2

def _parse_clause_raw(c,speed):
    t=' '+c.lower().strip()+' '
    if not t.strip():return None,speed
    if _has(t,SLOW):speed='slow'
    if _has(t,FAST):speed='fast'
    if re.search(r'언도킹|도킹\s*(?:해제|풀)|undock|(?:도크|충전기|충전대|충전소)\s*에서\s*(?:나와|빠져|나가|벗어나|내려)|충전\s*(?:그만|끝)',t):return {'action':'undock'},speed
    if re.search(r'도킹|dock|충전\s*(?:좀\s*)?(?:하러|해|하자|시작)|충전기\s*(?:로|에(?!서)|쪽)|충전소|집\s*(?:으로|에)\s*(?:가|돌아)',t):return {'action':'dock'},speed
    if re.search(r'정지|멈춰|멈추|스톱|\bstop\b|\bhalt\b|그만\s*(?:돌|가|움직|해|와)|가만히|브레이크|brake',t):return {'action':'stop'},speed
    nb=re.search(r'(두|세|네|다섯|[2-9])\s*바퀴',t)
    if nb:
        n={'두':2,'세':3,'네':4,'다섯':5}.get(nb.group(1)) or int(nb.group(1))
        if 360*n>MAX_TOTAL_DEG:raise ParseError(f'회전은 한 번에 최대 {MAX_TOTAL_DEG:.0f}도({MAX_TOTAL_DEG/360:.0f}바퀴)입니다.')
        return {'action':'turn_angle','direction':'right' if _has(t,RIGHT) and not _has(t,LEFT) else 'left','angle_deg':360.0*n,'speed':'slow'},speed
    left,right=_has(t,LEFT),_has(t,RIGHT)
    deg=DEG.search(t);sec=SEC.search(t);dist=DIST.search(t)
    if CONT.search(t):
        if left!=right and not _has(t,FWD):raise ParseError('계속 회전은 지원하지 않습니다. 각도로 입력하세요.')
        back_c=bool(re.search(r'뒤로|후진|back',t))
        return {'action':'continuous','dir':'back' if back_c else 'forward','max_s':30.0,'speed':speed},speed
    if dist:
        if deg or sec:raise ParseError('거리와 각도/시간을 한 구절에 섞지 마세요: "'+c.strip()+'"')
        if left!=right:raise ParseError('옆으로 거리 이동은 "왼쪽으로 90도 돌고 1m 가"처럼 회전 후 이동으로 입력하세요.')
        m=float(dist.group(1))/(100.0 if dist.group(2).lower().startswith(('cm','센티')) else 1.0)
        if not 0.10<=m<=MAX_TOTAL_M:raise ParseError(f'거리 이동은 0.1~{MAX_TOTAL_M:.0f}m만 허용합니다.')
        back_d=bool(re.search(r'뒤로|후진|물러|후퇴|빠지|빠져|back|reverse',t))
        return {'action':'move_distance','distance_m':round(-m if back_d else m,3)},speed
    if (deg or sec) and (_has(t,FWD) or re.search(r'뒤로|후진|back',t)) and (deg or _has(t,TURN)) and not re.search(r'뒤\s*돌',t):
        raise ParseError('한 구절에 회전과 이동이 섞여 있습니다. "~하고", "~후", "그리고"로 나눠 입력하세요: "'+c.strip()+'"')
    if re.search(r'반\s*바퀴',t) and not deg:
        return {'action':'turn_angle','direction':'right' if right and not left else 'left','angle_deg':180.0,'speed':'slow'},speed
    if re.search(r'뒤\s*돌|뒤로\s*돌|돌아\s*서|u\s*턴|유턴|turn\s*around|about\s*face',t) and not deg and not (left or right):
        return {'action':'turn_angle','direction':'left','angle_deg':180.0,'speed':'slow'},speed
    if re.search(r'한\s*바퀴|full\s*turn',t) and not deg:
        return {'action':'turn_angle','direction':'right' if right and not left else 'left','angle_deg':360.0,'speed':'slow'},speed
    if deg or re.search(r'직각|right\s*angle',t):
        a=float(deg.group(1)) if deg else 90.0
        if left and right:raise ParseError('왼쪽과 오른쪽이 함께 있어 회전 방향을 정할 수 없습니다.')
        if not (left or right):left=True        # no direction given -> counter-clockwise (left), ROS convention
        if not 1<=a<=MAX_TOTAL_DEG:raise ParseError(f'회전은 1~{MAX_TOTAL_DEG:.0f}도만 허용합니다.')
        return {'action':'turn_angle','direction':'left' if left else 'right','angle_deg':a,'speed':'slow'},speed
    dur=max(0.1,_num(sec.group(1))) if sec else None
    if dur is not None and dur>MAX_TOTAL_S:raise ParseError(f'한 동작은 최대 {MAX_TOTAL_S:.0f}초입니다.')
    # 2026-11-10 defaults when no number is given:
    #   "조금/살짝 앞으로(뒤로)" -> 0.2 m, "앞으로 가"/"뒤로 가" -> 0.3 m (odometry move_distance)
    #   "조금 왼쪽으로 돌아" -> 30 deg, "왼쪽으로 돌아/가" -> 90 deg, bare "회전해/돌아" -> left 90 deg
    if dur is None and re.search(r'\d',t):    # a number we could not read must never fall back to a default 90 deg / 0.3 m
        raise ParseError('숫자 단위를 해석하지 못했습니다 (예: 10도, 50cm, 2초): "'+c.strip()+'"')
    if (_has(t,FWD) or _has(t,BACK)) and left!=right and _has(t,TURN) and not re.search(r'뒤\s*돌',t):
        raise ParseError('한 구절에 이동과 회전이 같이 있습니다. "~하고"로 나눠 주세요: "'+c.strip()+'"')
    little=bool(re.search(r'살짝|조금|약간|slightly|a\s*bit|a\s*little',t))
    fwd,back=_has(t,FWD),_has(t,BACK)
    if back and not re.search(r'뒤\s*돌',t):
        if dur is not None:return {'action':'back','duration':dur,'speed':speed},speed
        return {'action':'move_distance','distance_m':-(DEFAULT_LITTLE_M if little else DEFAULT_MOVE_M)},speed
    if left!=right and (_has(t,TURN) or not fwd):
        if dur is None:
            return {'action':'turn_angle','direction':'left' if left else 'right','angle_deg':DEFAULT_LITTLE_DEG if little else 90.0,'speed':'slow'},speed
        return {'action':'left' if left else 'right','duration':dur,'speed':speed},speed
    if not (left or right) and not fwd and re.search(r'(?:회전|돌아|돌려|돌자|turn|rotate|spin)',t) and dur is None:
        return {'action':'turn_angle','direction':'left','angle_deg':DEFAULT_LITTLE_DEG if little else 90.0,'speed':'slow'},speed
    if fwd or re.search(r'(?:^|\s)(?:가|가자|가줘|가봐|이동|go|move|drive)(?:\s|$)',t):
        if dur is not None:return {'action':'forward','duration':dur,'speed':speed},speed
        return {'action':'move_distance','distance_m':DEFAULT_LITTLE_M if little else DEFAULT_MOVE_M},speed
    if re.search(r'^\s*(?:느리게|천천히|빠르게|빨리|slow|fast)\s*(?:해|모드)?\s*$',t.strip()):
        return {'action':'set_speed','speed':speed},speed
    raise ParseError('이 부분을 동작으로 해석하지 못했습니다: "'+c.strip()+'"')

def parse(text,speed='slow'):
    """Return list of steps; ParseError if any clause is not understood (never silently drops a clause)."""
    text=normalize(text)
    sq=_SQUARE.search(text)
    if sq:                                            # "1m 정사각형 그려" -> 4 x (move, left 90)
        d=float(sq.group(1));side='right' if re.search(r'오른|우측|right',text) else 'left'
        if d>3:raise ParseError('정사각형 한 변은 3m 이하만 지원합니다.')
        return expand([s for _ in range(4) for s in ({'action':'move_distance','distance_m':d},{'action':'turn_angle','direction':side,'angle_deg':90.0,'speed':'slow'})])
    rt=_ROUND.search(text)
    if rt:                                            # "앞으로 1m 갔다가 돌아와" -> go, then reverse the same distance
        out=parse(text[:rt.start()]+' 가',speed)
        if not all(s['action']=='move_distance' for s in out):raise ParseError('"갔다가 돌아와"는 거리 이동(예: 앞으로 1m)만 지원합니다.')
        return expand(out+[dict(s,distance_m=-s['distance_m']) for s in reversed(out)])
    text=re.sub(r'(돌아|돌려)\s+(?=왼|오른|앞|뒤|\d)',r'\1 ⏎ ',text)    # "왼쪽으로 돌아 오른쪽으로 돌아"
    clauses=[c for c in SPLIT.split(VERB_END.sub(r'\1 ⏎ ',str(text))) if c and c.strip()]
    # "가고/하고" are swallowed by SPLIT; re-attach the verb meaning: clause with only direction+time is motion.
    steps=[]
    for c in clauses:
        k=1;r=_REP.search(c)
        if r:                                         # "앞으로 1m 두번", "90도 두 번 돌아" (explicit amount only)
            k=_REPN.get(r.group(1)) or int(r.group(1));c=c[:r.start()]+' '+c[r.end():]
            if not (DEG.search(c) or DIST.search(c) or SEC.search(c)):raise ParseError('반복 횟수는 거리/각도/시간과 함께 입력하세요 (예: 90도 두 번).')
        step,speed=parse_clause(c,speed)
        if step is None:continue
        steps+=[dict(step) for _ in range(k)]
    if not steps:raise ParseError('동작을 찾지 못했습니다.')
    steps=expand(steps)
    if len(steps)>16:raise ParseError('한 번에 16단계까지만 실행합니다.')
    a=[s['action'] for s in steps]
    if 'dock' in a and 'undock' in a:raise ParseError('도킹과 언도킹을 한 명령에 같이 넣을 수 없습니다.')
    return steps

def expand(steps):
    """Split long motions into gateway-sized segments (<=3 s, <=180 deg, <=3 m); LiDAR is re-checked per segment."""
    import math
    out=[]
    for s in steps:
        a=s['action']
        if a in ('forward','back','left','right') and s['duration']>3.0:
            n=math.ceil(s['duration']/3.0);out+= [dict(s,duration=round(s['duration']/n,3)) for _ in range(n)]
        elif a=='turn_angle' and s['angle_deg']>180:
            n=math.ceil(s['angle_deg']/180.0);out+=[dict(s,angle_deg=round(s['angle_deg']/n,2)) for _ in range(n)]
        elif a=='move_distance' and abs(s['distance_m'])>CHUNK_M:
            n=math.ceil(abs(s['distance_m'])/CHUNK_M);out+=[dict(s,distance_m=round(s['distance_m']/n,3)) for _ in range(n)]
        else:out.append(s)
    return out

def evidence_ok(text,steps):
    """Accept a VLM plan only if every step is supported by words/numbers in the user's text."""
    t=' '+str(text).lower()+' '
    nums={float(x) for x in re.findall(r'\d+(?:\.\d+)?',t)}|{float(v) for k,v in NUM_WORDS.items() if re.search(r'(?:^|\s)'+re.escape(k)+r'\s*(?:초|second)',t)}
    for s in steps:
        a=s.get('action')
        if a in ('forward','back','left','right'):
            d=float(s.get('duration',0.5))
            if d not in nums and abs(d-0.5)>1e-6:return False
            words={'forward':FWD+(' go',' move'),'back':BACK,'left':LEFT,'right':RIGHT}[a]   # 2026-11-11: bare "가" (날아가) is not evidence
            if not _has(t,words):return False
        elif a=='turn_angle':
            ang=float(s.get('angle_deg',0))
            implied={180.0} if re.search(r'뒤\s*돌|u\s*턴|유턴|반\s*바퀴|turn\s*around',t) else set()
            implied|={90.0} if re.search(r'직각|right\s*angle|turn\s*(?:left|right)\b',t) else set()
            if ang not in nums and ang not in implied:return False
            if s.get('direction')=='left' and not _has(t,LEFT) and 180.0 not in implied:return False
            if s.get('direction')=='right' and not _has(t,RIGHT):return False
        elif a=='undock':
            if not re.search(r'언도킹|도킹\s*해제|undock|나와|빠져',t):return False
        elif a=='dock':
            if not re.search(r'도킹|dock|충전',t) or re.search(r'언도킹|undock',t):return False
        elif a=='stop':
            if not re.search(r'정지|멈|stop|halt|서',t):return False
        elif a=='set_speed':pass
        else:return False
    return True
