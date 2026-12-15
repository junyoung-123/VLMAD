"""Chat control: camera (VLM grounding) + LiDAR guarded approach to a visible object.

2026-11-10. "앞에 보이는 의자 향해 전진" ->
  1) fresh RGB frame -> Qwen3-VL bbox of the target
  2) bbox centre -> bearing (OAK RGB preview HFOV ~69 deg) -> odometry turn_angle
  3) short bounded forward steps sized from the gateway's LiDAR front distance
  4) re-observe with the camera after every turn/advance; stop near the object.
Only existing gateway chat primitives are used (turn_angle / forward), so the
robot-side LiDAR gate (front 0.65 m, turn 0.50 m) still applies to every step.
"""
import base64,io,json,os,re,time
from pathlib import Path
import requests
from PIL import Image

DATA=Path(__file__).resolve().parent/'data'
TRANSLATE_CACHE=DATA/'translate_cache.json'
MODEL=os.environ.get('NANO_VLM_URL','http://127.0.0.1:8088/v1/chat/completions')
HFOV_DEG=64.0          # from camera_info fx=512 @640px (bearing now uses lidar_fusion.bearing_from_u)
ALIGN_DEG=6.0          # do not turn for smaller errors
ARRIVE_M=0.40          # stop when LiDAR range to the object/front is at/below this (~0.19 m from the bumper; gateway stops at 0.10 m)
STEP_MAX_M=3.00        # one odometry move_distance straight to the stand-off point (gateway chat cap 3 m)
SLOW_MPS=0.10          # gateway chat "slow" linear speed
MAX_ROUNDS=5
MAX_SECONDS=240

OBJECTS={'의자':'chair','책상':'desk','테이블':'table','사람':'person','박스':'box','상자':'box',
         '모니터':'monitor','티비':'television','tv':'television','문':'door','병':'bottle',
         '가방':'bag','노트북':'laptop','소파':'sofa','선반':'shelf','쓰레기통':'trash can',
         '화분':'plant','카트':'cart','소화기':'fire extinguisher','기둥':'pillar','냉장고':'refrigerator','프린터':'printer','정수기':'water dispenser','자판기':'vending machine','로봇':'robot','chair':'chair','table':'table','person':'person',
         'box':'box','door':'door','desk':'desk','bottle':'bottle','bag':'bag'}
_NOUN='|'.join(sorted(map(re.escape,OBJECTS),key=len,reverse=True))
_GOAL=re.compile(r'('+_NOUN+r')\s*(?:을|를|이|가)?\s*(?:향해|향하여|쪽으로|쪽|방향으로|으로|로|까지|앞으로|한테|에게)\s*'
                 r'(?:서\s*)?(?:천천히\s*)?(?:전진|직진|가|이동|접근|다가|와|가줘|가봐|\s*[!.]?\s*$)',re.I)
_EN=re.compile(r'(?:go|move|drive|head)\s+(?:to|toward|towards)\s+(?:the\s+|a\s+)?(?:(red|blue|black|white|yellow|green|gray|grey|orange|brown)\s+)?('+_NOUN+r')\b|approach\s+(?:the\s+|a\s+)?(?:(red|blue|black|white|yellow|green|gray|grey|orange|brown)\s+)?('+_NOUN+r')\b',re.I)

_GENERIC=re.compile(r'([가-힣A-Za-z]{1,12}?)\s*(?:을|를|이|가)?\s*(?:향해|향하여|쪽으로|방향으로|한테|에게|까지)\s*(?:서\s*)?(?:천천히\s*)?(?:전진|직진|가|이동|접근|다가)')
_NOT_OBJECT={'지금','바로','그냥','좀','다시','먼저','앞','뒤','왼','오른','왼쪽','오른쪽','위','아래','거기','저기','여기','이','저','그','이쪽','저쪽','그쪽','앞쪽','뒤쪽','정면','측면','좌','우','끝','벽쪽'}

COLORS={'빨간':'red','빨강':'red','파란':'blue','파랑':'blue','검은':'black','검정':'black','흰':'white','하얀':'white','노란':'yellow','노랑':'yellow','초록':'green','녹색':'green','회색':'gray','주황':'orange','갈색':'brown','분홍':'pink','보라':'purple'}

class Blocked(ValueError):pass

SELECT_KO={'near':'가장 가까운','far':'가장 먼','big':'가장 큰','small':'가장 작은','center':'가운데','left':'가장 왼쪽','right':'가장 오른쪽'}
def selector(text):
    """Which instance to pick when several targets are visible (2026-11-10)."""
    t=str(text).lower()
    if re.search(r'가까운|가까이\s*있는|nearest|closest',t):return 'near'
    if re.search(r'(?:^|\s)먼\s|멀리\s*있는|가장\s*먼|제일\s*먼|farthest|furthest',t):return 'far'
    if re.search(r'(?:^|\s)(?:큰|커다란|제일\s*큰|가장\s*큰)\s|biggest|largest',t):return 'big'
    if re.search(r'(?:^|\s)(?:작은|제일\s*작은|가장\s*작은)\s|smallest',t):return 'small'
    if re.search(r'가운데|중앙|중간|middle|center|centre',t):return 'center'
    if re.search(r'왼|좌측|left',t):return 'left'
    if re.search(r'오른|우측|right',t):return 'right'
    return None

_ATTR_STOP=re.compile(r'중에|중에서|사이에서|에서|,|\.|그리고|하고')
_ATTR_GENERIC={'지금','저기','거기','여기','앞에','바로','눈앞에','보이는','있는','저','그','이','저쪽','그쪽','이쪽','앞','두','세','여러','개','대'}
_ATTR_END=re.compile(r'(?:는|은|된|한|인|진|린|운|던|ㄴ|없는|있는|않은)$')
def attribute(t,noun_start):
    """Free-form description right before the object noun: "옷 안 걸려있는 의자" -> "옷 안 걸려있는" (2026-11-11)."""
    words=t[:noun_start].split();out=[]
    for w in reversed(words):
        if _ATTR_STOP.search(w) or len(out)>=4:break
        out.insert(0,w)
    last=out[-1] if out else ''
    jong=(ord(last[-1])-0xAC00)%28 if last and '가'<=last[-1]<='힣' else -1
    if not out or not (_ATTR_END.search(last) or jong in (4,8)):return None   # ㄴ/ㄹ-final modifier (쓴, 걸린, 놓인)
    while out and out[0] in _ATTR_GENERIC:out.pop(0)
    phrase=' '.join(out)
    core=re.sub(r'가장|제일|가까운|가까이|멀리|(?:^|\s)먼|큰|커다란|작은|가운데|중앙|중간|왼쪽|오른쪽|왼|오른|좌측|우측|에|있는|보이는|\s','',phrase)
    core=re.sub('|'.join(COLORS),'',core)
    return phrase if len(core)>=2 else None

def _translate(noun,post=None):
    try:
        hit=json.loads(TRANSLATE_CACHE.read_text()).get(noun) if TRANSLATE_CACHE.exists() else None
        if hit:return hit                      # 2026-11-10: skip the VLM call for names seen before
    except (OSError,ValueError):pass
    r=(post or requests.post)(MODEL,json={'messages':[{'role':'user','content':
        'Translate this Korean object name into one short English noun phrase for object detection. Reply with the noun only.\n'+noun}],
        'temperature':0,'max_tokens':8,'stream':False},timeout=(2,20))
    r.raise_for_status()
    word=re.sub(r'[^a-z ]','',r.json()['choices'][0]['message']['content'].lower()).strip()
    if not 1<=len(word)<=30:raise Blocked('목표 물체 이름을 해석하지 못했습니다: '+noun)
    try:
        cache=json.loads(TRANSLATE_CACHE.read_text()) if TRANSLATE_CACHE.exists() else {}
        cache[noun]=word;TRANSLATE_CACHE.write_text(json.dumps(cache,ensure_ascii=False))
    except (OSError,ValueError):pass
    return word

def parse_visual_goal(text,translate=None):
    """Return (english_target, side) or None when the text is not an object-approach command."""
    t=str(text).strip()
    # "소화기 앞까지 이동", "의자 옆까지 가" -> goal is the object, not the direction word
    t=re.sub(r'('+_NOUN+r'|[가-힣A-Za-z]{2,12})\s*(?:의\s*)?(?:앞|옆|근처|가까이|바로\s*앞)\s*(?:에\s*)?까지',r'\1까지',t)
    t=re.sub(r'('+_NOUN+r')\s*(?:의\s*)?(?:앞|옆|근처)\s*(?:으로|로|쪽으로)',r'\1로',t)
    t=re.sub(r'('+_NOUN+r')\s*(?:에|에게)\s*(?=다가|접근)',r'\1로 ',t)
    side=selector(t)
    color=next((v for k,v in COLORS.items() if re.search(k+r'[가-힣]*\s*(?:[가-힣]+\s*)?(?:향해|쪽|한테|에게|까지|으로|로)',t)),None)
    m=_GOAL.search(t) or _EN.search(t)
    if m:
        if m.re is _EN:
            col=m.group(1) or m.group(3);noun=m.group(2) or m.group(4)
            return ((col.lower()+' ') if col else '')+OBJECTS[noun.lower()],side
        gi=next(i for i,g in enumerate(m.groups(),1) if g);noun=m.group(gi)
        a=attribute(t,m.start(gi))
        if a:side='attr:'+a
        return ((color+' ') if color else '')+OBJECTS[noun.lower()],side
    # 2026-11-11: "오른쪽에 있는 책상", "모니터 중에 큰 거" (no verb): selector words + one known object only
    bare=re.search('('+_NOUN+')',t)
    if bare:
        rest=(t[:bare.start()]+' '+t[bare.end():]).lower()
        rest=re.sub(r'중에서|중에|중|에서|에|있는|보이는|거|것|저기|저|그|제일|가장|쪽|좀|요|!|\?|\.|,|가까운|가까이|멀리|먼|큰|작은|가운데|중앙|중간|왼쪽|오른쪽|왼편|오른편|좌측|우측|두|세|개|대','',rest)
        if not rest.strip():return OBJECTS[bare.group(1).lower()],side
    g=_GENERIC.search(t)
    if g and g.group(1) not in _NOT_OBJECT and not re.search(r'\d',t[max(0,g.start(1)-1):g.end(1)]):
        noun=g.group(1)
        a=attribute(t,g.start(1))
        if a:side='attr:'+a
        if noun.lower() in OBJECTS:return OBJECTS[noun.lower()],side
        if re.fullmatch(r'[A-Za-z]+',noun):return noun.lower(),side
        return (translate or _translate)(noun),side
    return None

def _frame(after=0.0,timeout=6.0):
    path=DATA/'camera_latest.jpg';end=time.time()+timeout
    while time.time()<end:
        try:
            with path.open('rb') as f:
                stamp=os.fstat(f.fileno()).st_mtime;raw=f.read()
            if stamp>after and time.time()-stamp<=1.5:
                with Image.open(io.BytesIO(raw)) as im:
                    im=im.convert('RGB');b=io.BytesIO();im.save(b,'JPEG',quality=85)
                return b.getvalue(),stamp
        except OSError:pass
        time.sleep(.15)
    raise Blocked('최신 카메라 영상이 없습니다 (OAK 스트림 확인).')

def _boxes(text,target):
    text=re.sub(r'^```(?:json)?|```$','',text.strip(),flags=re.M).strip()
    try:obj=json.loads(text)
    except ValueError:
        obj=[{'bbox_2d':[float(v) for v in m]} for m in re.findall(r'\[\s*(\d+(?:\.\d+)?)\s*,\s*(\d+(?:\.\d+)?)\s*,\s*(\d+(?:\.\d+)?)\s*,\s*(\d+(?:\.\d+)?)\s*\]',text)]
    if isinstance(obj,dict):obj=[obj]
    out=[]
    for o in obj if isinstance(obj,list) else []:
        b=o.get('bbox_2d') if isinstance(o,dict) else None
        if not isinstance(b,list) or len(b)!=4:continue
        try:x1,y1,x2,y2=[float(v) for v in b]
        except (TypeError,ValueError):continue
        if not (0<=x1<x2<=1000 and 0<=y1<y2<=1000):continue
        if (x2-x1)*(y2-y1)<400:continue          # <0.04% of image: noise
        out.append((x1,y1,x2,y2))
    return out

def locate_presence(target,post=None):
    """Camera yes/no: is the target clearly visible now? (used by conditional chat commands)"""
    image,_=_frame()
    from inference_budget import image_inference
    with image_inference():
        v=(post or requests.post)(MODEL,json={'messages':[{'role':'user','content':[
            {'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+base64.b64encode(image).decode()}},
            {'type':'text','text':'Look carefully. Is an actual '+target+' (a distinct object, not a wall, floor, door or flat panel) clearly visible in this image? Answer only yes or no.'}]}],
            'temperature':0,'max_tokens':3,'stream':False},timeout=(3,60))
    v.raise_for_status()
    return v.json()['choices'][0]['message']['content'].strip().lower().startswith('yes')

_NEG_VERB=r'(?=걸|놓|올|덮|씌|있|켜|앉|묻|붙|달|꽂|쌓|넣|들|입|매|열|닫|치|꺼)'
def split_negation(desc):
    """'옷 안 걸려 있는' -> ('옷 걸려 있는', True); '옷 없는' -> ('옷 있는', True). Negation is applied in code, not by the VLM."""
    d=str(desc);neg=False
    d2=re.sub(r'안\s*'+_NEG_VERB,'',d)
    if d2!=d:neg=True;d=d2
    for a,b in (('없는','있는'),('지 않은','은'),('지않은','은'),('지 않는','는'),('지않는','는'),('아닌','인')):
        if a in d:neg=True;d=d.replace(a,b)
    return re.sub(r'\s+',' ',d).strip(),neg

def pick_attr(image,boxes,target,desc,post=None):
    """Crop every detected box; ask the VLM a positive yes/no per crop and invert in code for negated descriptions.
    Returns the index of the best matching box, or None."""
    pos,neg=split_negation(desc)
    from inference_budget import image_inference
    hits=[]
    with Image.open(io.BytesIO(image)) as im:
        im=im.convert('RGB');W,H=im.size
        for i,b in enumerate(boxes):
            x1,y1,x2,y2=b[0]*W/1000,b[1]*H/1000,b[2]*W/1000,b[3]*H/1000;mx,my=(x2-x1)*0.08,(y2-y1)*0.08
            c=im.crop((max(0,x1-mx),max(0,y1-my),min(W,x2+mx),min(H,y2+my)));buf=io.BytesIO();c.save(buf,'JPEG',quality=85)
            content=[{'type':'image_url','image_url':{'url':'data:image/jpeg;base64,'+base64.b64encode(buf.getvalue()).decode()}},
                     {'type':'text','text':f'This image shows a {target}. Is this Korean description true for it: "{pos} {target}"? '
                      'Look closely at what is on, hanging from or around the object. Answer only yes or no.'}]
            with image_inference():
                r=(post or requests.post)(MODEL,json={'messages':[{'role':'user','content':content}],'temperature':0,'max_tokens':3,'stream':False},timeout=(3,60))
            r.raise_for_status()
            yes=r.json()['choices'][0]['message']['content'].strip().lower().startswith('yes')
            if yes!=neg:hits.append(i)
    if not hits:return None
    return max(hits,key=lambda i:(boxes[i][2]-boxes[i][0])*(boxes[i][3]-boxes[i][1]))

def locate(target,side=None,after=0.0,post=None):
    """Return dict(bearing_deg (+left), box, count, frame_stamp, seconds) or None if not visible."""
    image,stamp=_frame(after)
    url='data:image/jpeg;base64,'+base64.b64encode(image).decode()
    from inference_budget import image_inference
    start=time.monotonic()
    # 2026-11-10 speed: yes/no first (the image KV is cached and reused by the grounding call);
    # an absent target costs ~1.5 s instead of ~5 s. Grounding output is grammar-constrained
    # (no ``` fence / free text) -> fewer generated tokens, always parseable.
    with image_inference():
        v=(post or requests.post)(MODEL,json={'messages':[{'role':'user','content':[
            {'type':'image_url','image_url':{'url':url}},
            {'type':'text','text':'Look carefully. Is an actual '+target+' (a distinct object, not a wall, floor, door or flat panel) clearly visible in this image? Answer only yes or no.'}]}],
            'temperature':0,'max_tokens':3,'stream':False},timeout=(3,60))
    v.raise_for_status()
    if not v.json()['choices'][0]['message']['content'].strip().lower().startswith('yes'):return None
    label=re.sub(r'[^a-z0-9 ]','',target.lower())[:40] or 'object'
    grammar=('root ::= "[]" | "[\\n\\t" box (",\\n\\t" box){0,5} "\\n]"\n'
             'box ::= "{\\"bbox_2d\\": [" n ", " n ", " n ", " n "], \\"label\\": \\"'+label+'\\"}"\n'
             'n ::= [0-9] | [1-9][0-9] | [1-9][0-9][0-9] | "1000"\n')
    payload={'messages':[{'role':'user','content':[
        {'type':'image_url','image_url':{'url':url}},
        {'type':'text','text':'Locate every '+target+' in the image, output the bbox coordinates using JSON format.'}]}],
        'temperature':0,'max_tokens':200,'stream':False,'grammar':grammar}
    with image_inference():
        r=(post or requests.post)(MODEL,json=payload,timeout=(3,90))
        if getattr(r,'status_code',200)>=400:  # grammar rejected by server -> free-form fallback
            payload.pop('grammar');r=(post or requests.post)(MODEL,json=payload,timeout=(3,90))
    r.raise_for_status()
    boxes=_boxes(r.json()['choices'][0]['message']['content'],target)
    if not boxes:return None
    attr_note=None
    if side and str(side).startswith('attr:'):
        desc=side[5:]+' '+target
        k=pick_attr(image,boxes,target,desc,post)
        if k is None:return None                     # nothing matches the description -> "not found"
        attr_note=f'"{side[5:]}" 조건으로 {len(boxes)}개 중 {k+1}번 선택'
        boxes=[boxes[k]];side=None
    centre=lambda b:(b[0]+b[2])/2
    area=lambda b:(b[2]-b[0])*(b[3]-b[1])
    import lidar_fusion as lf
    def dist(b):
        try:return lf.box_distance(b)
        except (OSError,ValueError,KeyError):return None
    ranged=[(b,dist(b)) for b in boxes] if side in ('near','far') and len(boxes)>1 else []
    ranged=[(b,d) for b,d in ranged if d]
    if side=='left':box=min(boxes,key=centre)
    elif side=='right':box=max(boxes,key=centre)
    elif side=='center':box=min(boxes,key=lambda b:abs(centre(b)-500))
    elif side=='small':box=min(boxes,key=area)
    elif side=='near' and ranged:box=min(ranged,key=lambda x:x[1]['distance_m'])[0]
    elif side=='far' and ranged:box=max(ranged,key=lambda x:x[1]['distance_m'])[0]
    elif side=='far':box=min(boxes,key=area)
    else:box=max(boxes,key=area)   # big / near without LiDAR / default: largest = usually nearest
    bearing=lf.bearing_from_u(centre(box)*lf.W/1000.0)            # camera_info K, +left / -right
    lidar=next((d for b,d in ranged if b is box),None) or dist(box)
    source='lidar'
    g=lf.ground_distance(box)
    if lidar is None:                       # LiDAR plane missed it: range from the floor contact point
        lidar=g;source='camera_ground' if lidar else None
    elif g and lidar['distance_m']>g['distance_m']+0.30:
        # 2026-11-11: chair/table legs are thin, the 19 cm LiDAR plane hits the wall behind -> use the floor contact
        lidar=g;source='camera_ground'
    return {'bearing_deg':round(bearing,1),'box':[round(v) for v in box],'count':len(boxes),
            'distance_m':lidar['distance_m'] if lidar else None,'lidar_points':lidar.get('points',0) if lidar else 0,'distance_source':source,
            'frame_stamp':stamp,'seconds':round(time.monotonic()-start,1),'attr_note':attr_note,
            'clipped':source=='camera_ground' and box[3]>=985}   # floor contact below the frame -> object within ~0.7 m

def run(text,goal,pipeline,progress=lambda s:None,arrive=None,detour=True):
    target,side=goal
    ARRIVE=float(arrive or ARRIVE_M)
    token=getattr(pipeline,'cancel_generation',0)
    log=[];moved=False;started=time.monotonic();last_motion=0.0
    def cancelled():return getattr(pipeline,'cancel_generation',0)!=token
    def status():
        s=pipeline._request({'action':'status'},False)
        if not s.get('ok'):raise Blocked('게이트웨이 상태 확인 실패: '+str(s.get('message')))
        if s.get('is_docked'):raise Blocked('충전 도크에 결합돼 있습니다. 먼저 언도킹하세요.')
        if not s.get('scan_fresh') or not s.get('odom_fresh'):raise Blocked('LiDAR/오도메트리 데이터가 최신이 아닙니다.')
        if s.get('output_conflict') or s.get('manual_button'):raise Blocked('수동 조작 우선 상태입니다.')
        return s
    def act(step):
        nonlocal moved,last_motion
        if cancelled():raise Blocked('정지 요청으로 취소했습니다.')
        res=pipeline._request(step,True);last_motion=time.time()
        if not res.get('ok') or res.get('status')!='done':
            pipeline._request({'action':'halt'},False)
            raise Blocked(str(res.get('message',res.get('status','실행 실패'))))
        moved=True;return res
    try:
        for rnd in range(1,MAX_ROUNDS+1):
            if time.monotonic()-started>MAX_SECONDS:raise Blocked('시간 제한 초과')
            s=status();front=s.get('front_distance_m')
            progress(f'[{rnd}] 카메라로 {target} 찾는 중 … (LiDAR 정면 {front} m)')
            seen=locate(target,side,after=last_motion+0.3)
            if cancelled():raise Blocked('정지 요청으로 취소했습니다.')
            if seen is None:
                raise Blocked(f'카메라에서 {target}을(를) 찾지 못했습니다.'+(' 이동은 하지 않았습니다.' if not moved else ''))
            b=seen['bearing_deg']
            od=seen.get('distance_m')
            log.append(f'[{rnd}] {target} {seen["count"]}개 인식'+(f' ({SELECT_KO[side]} 것 선택)' if side in SELECT_KO and seen["count"]>1 else '')+(f' ({seen["attr_note"]})' if seen.get('attr_note') else '')+f', 선택 bbox {seen["box"]} → 방향 {"왼쪽" if b>0 else "오른쪽"} {abs(b):.0f}°'
                       +((f', LiDAR 거리 {od:.2f} m' if seen.get('distance_source')=='lidar' else f', 카메라 바닥접점 거리 {od:.2f} m (LiDAR 평면 밖)') if od is not None else ', 거리 측정 불가')+f' ({seen["seconds"]}s)')
            if abs(b)>ALIGN_DEG:
                progress(log[-1]+f'\n→ {abs(b):.0f}° 회전')
                act({'action':'turn_angle','direction':'left' if b>0 else 'right','angle_deg':round(abs(b),1),'speed':'slow'})
                log.append(f'    회전 {"왼쪽" if b>0 else "오른쪽"} {abs(b):.0f}° 완료')
                if abs(b)>15:continue          # big correction: re-observe before driving
            s=status();front=s.get('front_distance_m')
            if front is None:raise Blocked('LiDAR 정면 거리 정보가 없습니다.')
            gap=min(front,od) if od is not None and abs(b)<=15 else front   # object range from camera+LiDAR fusion
            cam_range=seen.get('distance_source')=='camera_ground' and od is not None and abs(b)<=15
            if cam_range and seen.get('clipped'):
                log.append(f'도착: {target} 아랫부분이 화면 밖 (카메라 기준 약 0.7 m 이내) → 더 다가가지 않음');return True,log
            if gap<=ARRIVE:
                log.append(f'도착: {target}까지 LiDAR {gap:.2f} m (목표 {ARRIVE} m 이내)')
                return True,log
            dist=round(max(0.10,min(STEP_MAX_M,gap-ARRIVE+0.03)),3)
            if cam_range and gap>1.2:dist=round(gap-0.9,3)   # camera range is coarse at distance: stop ~0.9 m short and re-measure
            fg=s.get('front_gap_m')
            if detour and od is not None and fg is not None and fg<dist-0.05 and fg+0.171<od-0.25:
                # something other than the target sits on the straight line -> plan around it with Nav2
                log.append(f'    직선 경로에 장애물 (몸체 앞 {fg:.2f}m, 목표 {od:.2f}m) → Nav2 우회 경로로 전환')
                progress(log[-1])
                import fusion_navigation
                res=fusion_navigation.run('',pipeline,progress,(target,side),seen=seen)
                log+=res.get('log',[]);moved=moved or bool(res.get('executed'))
                return res.get('status')=='arrived',log
            progress(log[-1]+f'\n→ 전진 {dist:.2f} m (LiDAR 정면 {front:.2f} m)')
            act({'action':'move_distance','distance_m':dist,'speed':'slow'})   # odometry closed loop
            after=status().get('front_distance_m')
            log.append(f'    전진 {dist:.2f} m (오도메트리), LiDAR 정면 {front:.2f} → {after} m')
            if cam_range and gap<=1.2:
                log.append(f'도착: 카메라 바닥접점 기준 {target} 앞 약 {ARRIVE:.2f} m');return True,log
            if after is not None and after<=ARRIVE:
                log.append(f'도착: LiDAR 정면 {after:.2f} m')
                return True,log
        log.append(f'{MAX_ROUNDS}회 관측·이동 후 종료 (안전 상한). 다시 명령하면 이어서 접근합니다.')
        return False,log
    except Blocked as e:
        log.append('중단: '+str(e));return False,log
    except Exception as e:
        if moved:pipeline._request({'action':'halt'},False)
        log.append('오류: '+str(e));return False,log
