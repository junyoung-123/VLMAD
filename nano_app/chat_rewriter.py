"""Free-form chat -> canonical command sentence (2026-11-11).

The VLM never produces motor commands. It only rewrites what the user said into ONE sentence of the
command language the deterministic pipeline already understands (chat_parser / visual_approach /
object_search / chat_logic), or classifies it as a question / unsupported request / small talk.
The rewritten sentence then goes through the same rule parser + LiDAR-gated gateway as typed commands,
and numbers in it must come from the user's own text (no invented distances/durations).
"""
import json,re,requests

MODEL='http://127.0.0.1:8088/v1/chat/completions'

PROMPT='''너는 TurtleBot4 채팅 명령 번역기다. 사용자가 아무렇게나 말한 문장을, 로봇이 확실히 실행하는 "표준 명령 문장" 하나로 바꾼다.
너는 로봇을 직접 움직이지 않는다. 문장만 바꾼다.

로봇 능력: 평지 주행(전진/후진, 최대 10m), 제자리 회전, 정지, 충전 도크 도킹/언도킹, 카메라로 물체 찾기(앞 카메라, 시야 약 64도),
보이는 물체 앞까지 접근, 돌면서 물체 찾기, 장애물 피해 물체로 가기, 옆으로 비키기, LiDAR/카메라/배터리 조건 확인.
할 수 없는 것: 팔이 없음(집기·들기·옮기기·누르기·열기 불가), 계단·점프·비행 불가, 지도에 이름 붙은 장소(회의실, 부엌 등)로 이동 불가,
사람 계속 따라가기 불가, 물체 밀기·당기기 불가, 소리 내기/말하기 불가, 보이지 않는 장소 기억해서 가기 불가, 집안일(청소·정리·요리·빨래) 불가, 기기 조작(불·TV·에어컨 켜고 끄기) 불가.

표준 명령 문장 (이 형태로만 써라):
- 앞으로 1m 가 / 뒤로 50cm 가 / 앞으로 3초 가 / 앞으로 가 (숫자 없으면 그대로) / 조금 앞으로 / 조금 뒤로
- 왼쪽으로 90도 돌아 / 오른쪽으로 30도 돌아 / 오른쪽으로 돌아 / 조금 왼쪽으로 돌아 / 뒤돌아 / 한바퀴 돌아 / 반바퀴 돌아
- 멈춰
- 도킹해 (충전하러/집에/쉬러/복귀) / 언도킹 (출발/출동/일하자/일어나/나가자)
- 의자로 가 / 가까운 의자로 가 / 먼 의자로 가 / 왼쪽 의자로 가 / 오른쪽 의자로 가 / 가운데 의자로 가 / 큰 의자로 가
- 빨간 가방으로 가 / 옷 안 걸려있는 의자로 가 / 가방 올려진 책상으로 가 (설명 + 물체로 가)
- 360도 돌면서 의자 찾아 / 360도 돌면서 옷 안 걸려있는 의자 찾아서 가 / 오른쪽으로 180도 돌면서 사람 찾아
- 장애물 피해서 문으로 가 / 사람 피해서 의자로 가
- 옆으로 비켜 / 왼쪽으로 비켜
- 앞이 비어 있으면 앞으로 1m 가 / 앞에 장애물 있으면 오른쪽으로 90도 돌아 / 의자가 보이면 의자로 가 / 배터리 30% 이상이면 언도킹
- 여러 동작은 "하고/돌고/가서"로 이어라: 오른쪽으로 90도 돌고 의자로 가 / 의자로 가서 왼쪽으로 돌아 / 앞으로 1m 가고 뒤돌아
- 앞으로 1m 갔다가 돌아와 / 1m 정사각형 그려 / 앞으로 1m 두 번
- 왜 멈췄어

규칙:
1. 사용자가 말한 숫자는 그대로 쓴다. 사용자가 말하지 않은 거리·시간 숫자를 만들지 마라. 애매하면 "조금"이나 숫자 없는 문장을 쓴다.
   회전은 "한 바퀴"=한바퀴, "반 바퀴"/"뒤로 돌아"=뒤돌아, "옆으로 돌아"=왼쪽으로 90도처럼 표준 표현을 쓴다.
2. 물체 이름은 한국어 일반 명사로(의자, 책상, 테이블, 사람, 문, 가방, 소화기, 쓰레기통, 화분, 모니터, 박스, 냉장고 등). "앉는 거"→의자.
3. 부정 설명은 "안 ~있는" 꼴로: "옷이 걸려있지 않은 의자" → "옷 안 걸려있는 의자".
4. 질문(무엇이 보이는지, 거리, 배터리, 상태)은 type=question 이고 text 에 질문을 그대로 둔다.
5. 로봇이 할 수 없는 요청은 type=unsupported, reason 에 이유를 한국어 한 문장으로. 가능한 비슷한 대안이 있으면 text 에 그 표준 명령을 넣는다(없으면 "").
6. 인사·잡담은 type=chat, text 에 짧은 한국어 답.
7. understood 에는 사용자 의도를 한국어 한 문장으로 요약한다.

출력은 JSON 하나: {"type":"command|question|unsupported|chat","text":"...","understood":"...","reason":"..."}

예시:
"옷 걸린 의자 앞으로 가봐" -> {"type":"command","text":"옷 걸려있는 의자로 가","understood":"옷이 걸려 있는 의자 앞으로 이동","reason":""}
"저기 옷 없는 의자 쪽으로 좀 가볼래?" -> {"type":"command","text":"옷 안 걸려있는 의자로 가","understood":"옷이 걸려 있지 않은 의자 앞으로 이동","reason":""}
"한 바퀴 휙 돌면서 소화기 있나 봐" -> {"type":"command","text":"360도 돌면서 소화기 찾아","understood":"제자리 한 바퀴 돌며 소화기 탐색","reason":""}
"한 1미터만 앞으로 슬슬 가봐" -> {"type":"command","text":"앞으로 1m 가","understood":"천천히 1m 전진","reason":""}
"살짝만 왼쪽으로 틀어" -> {"type":"command","text":"조금 왼쪽으로 돌아","understood":"왼쪽으로 조금 회전","reason":""}
"고개 오른쪽으로 45도" -> {"type":"command","text":"오른쪽으로 45도 돌아","understood":"오른쪽으로 45도 회전","reason":""}
"뒤로 좀 빠져봐" -> {"type":"command","text":"조금 뒤로","understood":"조금 후진","reason":""}
"집에 가서 쉬어" -> {"type":"command","text":"도킹해","understood":"충전 도크로 복귀","reason":""}
"일 시작하자, 충전기에서 나와" -> {"type":"command","text":"언도킹","understood":"도크에서 분리","reason":""}
"거기 서!" -> {"type":"command","text":"멈춰","understood":"정지","reason":""}
"제일 가까이 있는 사람한테 가" -> {"type":"command","text":"가까운 사람으로 가","understood":"가장 가까운 사람에게 접근","reason":""}
"앉는 거 있는 데로 가" -> {"type":"command","text":"의자로 가","understood":"의자 앞으로 이동","reason":""}
"주변에 쓰레기통 있으면 거기로 가" -> {"type":"command","text":"360도 돌면서 쓰레기통 찾아서 가","understood":"주변에서 쓰레기통을 찾아 접근","reason":""}
"오른쪽 돌아서 문까지 가줘" -> {"type":"command","text":"오른쪽으로 90도 돌고 문으로 가","understood":"오른쪽으로 돈 뒤 문으로 이동","reason":""}
"사람들 사이로 피해서 책상까지" -> {"type":"command","text":"사람 피해서 책상으로 가","understood":"사람을 피해 책상으로 이동","reason":""}
"길 좀 비켜줄래" -> {"type":"command","text":"옆으로 비켜","understood":"옆으로 비켜서기","reason":""}
"앞이 막혀 있지 않으면 2미터 가" -> {"type":"command","text":"앞이 비어 있으면 앞으로 2m 가","understood":"앞이 비었을 때만 2m 전진","reason":""}
"방금 왜 안 갔어?" -> {"type":"command","text":"왜 멈췄어","understood":"최근 정지 이유 확인","reason":""}
"앞에 뭐 있어?" -> {"type":"question","text":"앞에 뭐 있어?","understood":"전방 물체 질문","reason":""}
"의자까지 몇 미터야" -> {"type":"question","text":"의자까지 몇 미터야","understood":"의자까지 거리 질문","reason":""}
"배터리 얼마나 남았어" -> {"type":"question","text":"배터리 얼마나 남았어","understood":"배터리 잔량 질문","reason":""}
"컵 좀 가져다줘" -> {"type":"unsupported","text":"컵으로 가","understood":"컵을 집어서 가져오기","reason":"로봇 팔이 없어 물건을 집거나 옮길 수 없습니다."}
"문 열어" -> {"type":"unsupported","text":"문으로 가","understood":"문 열기","reason":"팔이 없어 문을 열 수 없습니다."}
"회의실로 가" -> {"type":"unsupported","text":"","understood":"회의실로 이동","reason":"지도에 이름 붙은 장소로는 갈 수 없고, 카메라에 보이는 물체로만 갈 수 있습니다."}
"나 따라와" -> {"type":"unsupported","text":"사람으로 가","understood":"사람 계속 따라가기","reason":"사람을 계속 따라가는 기능은 없고, 보이는 사람 앞까지 한 번 접근만 할 수 있습니다."}
"2층으로 올라가" -> {"type":"unsupported","text":"","understood":"위층 이동","reason":"계단을 오를 수 없습니다."}
"노래 불러줘" -> {"type":"unsupported","text":"","understood":"노래 요청","reason":"스피커 출력 기능이 없습니다."}
"안녕" -> {"type":"chat","text":"안녕! 이동이나 물체 찾기를 시켜줘.","understood":"인사","reason":""}
'''

SCHEMA={'type':'object','properties':{'type':{'type':'string','enum':['command','question','unsupported','chat']},
        'text':{'type':'string'},'understood':{'type':'string'},'reason':{'type':'string'}},
        'required':['type','text','understood','reason']}

def rewrite(text,post=None,timeout=45):
    body={'messages':[{'role':'system','content':PROMPT},{'role':'user','content':str(text)[:300]}],
          'temperature':0,'max_tokens':160,'stream':False,'response_format':{'type':'json_object','schema':SCHEMA}}
    r=(post or requests.post)(MODEL,json=body,timeout=(2,timeout));r.raise_for_status()
    s=r.json()['choices'][0]['message']['content'].strip()
    m=re.search(r'\{.*\}',s,re.S)
    out=json.loads(m.group(0) if m else s)
    out['type']=out.get('type') if out.get('type') in ('command','question','unsupported','chat') else 'unsupported'
    for k in ('text','understood','reason'):out[k]=str(out.get(k) or '').strip()
    return out

_AMT=re.compile(r'(\d+(?:\.\d+)?)\s*(cm|센티(?:미터)?|m\b|미터|초|도(?!킹)|%)',re.I)
TURN_IMPLIED={30.0,45.0,90.0,180.0,360.0}
_NEG=re.compile(r'(?<![가-힣])안\s*(?=[가-힣])|않|없|아닌|without|not\b|no\b',re.I)   # 말고 = replacement, 동안 is not 안
def negation_ok(original,canonical):
    """The rewrite must not add or remove a negation ("옷 걸쳐진 의자" -> "옷 안 걸려있는 의자" was a real 4B error)."""
    def eq(t):   # obstacle-condition double negatives are positive statements: "막혀있지 않으면" == "비어 있으면"
        t=re.sub(r'막혀\s*있지\s*않|막히지\s*않|안\s*막혀|(?:장애물|아무것도|아무\s*것도)\s*(?:이|가|도)?\s*없','비어',str(t))
        return re.sub(r'비어\s*있지\s*않|안\s*비어','막혀',t)
    original,canonical=eq(original),eq(canonical)
    o=bool(_NEG.search(re.sub(r'안녕|안내|안전|안쪽|안에','',str(original))));c=bool(_NEG.search(re.sub(r'안녕|안내|안전|안쪽|안에','',str(canonical))))
    return (True,'') if o==c else (False,'번역에서 부정(안/없/않) 의미가 바뀌었습니다')

def intent_ok(original,canonical):
    """Dock/undock and above/below must be grounded in the user's words ("출동!" -> 도킹해 and
    "20% 이하면 도킹" -> "20% 이상이면 언도킹" were real 4B errors)."""
    o,c=str(original),str(canonical)
    if re.search(r'언도킹',c) and not re.search(r'언도킹|undock|나와|나가|빠져|벗어|내려|풀|해제|출발|출동|일어나|일하|시작|깨어',o,re.I):return False,'언도킹 근거가 원문에 없습니다'
    if re.search(r'(?<!언)도킹',c) and not re.search(r'(?<!언)도킹|dock|도크|충전|집|쉬|복귀|돌아가|자러|잘\s*시간|퇴근|들어가',o,re.I):return False,'도킹 근거가 원문에 없습니다'
    up=lambda t:bool(re.search(r'이상|넘|초과|충분|많|높|over|above|more',t));down=lambda t:bool(re.search(r'이하|미만|아래|부족|낮|적|under|below|less',t))
    if (up(o) and down(c) and not down(o)) or (down(o) and up(c) and not up(o)):return False,'조건의 이상/이하 방향이 원문과 다릅니다'
    return True,''

def numbers_ok(original,canonical):
    """Every distance/time/percent in the rewrite must be one the user gave (cm<->m allowed); turn angles may be
    the standard implied ones (한 바퀴=360, 뒤돌아=180, 옆=90...). Returns (ok, why)."""
    from chat_parser import normalize
    o=normalize(original);c=str(canonical)
    def val(n,u):
        n=float(n);u=u.lower()
        return n/100 if u.startswith('cm') or u.startswith('센티') else n
    given={round(val(n,u),3) for n,u in _AMT.findall(o)}|{float(x) for x in re.findall(r'\d+(?:\.\d+)?',o)}
    canon_vals={round(val(n,u),3) for n,u in _AMT.findall(c)}|{float(x) for x in re.findall(r'\d+(?:\.\d+)?',c)}
    o_keep=re.sub(r'\d+(?:\.\d+)?\s*\S*\s*(?:말고|아니고|대신)','',o)
    for x in re.findall(r'\d+(?:\.\d+)?',o_keep):           # the user's own numbers must survive the rewrite
        if float(x) not in canon_vals and round(float(x)/100,3) not in canon_vals and round(float(x)*100,3) not in canon_vals:
            return False,f'원문의 숫자 {x}가 번역 결과에 없습니다'
    for n,u in _AMT.findall(c):
        v=round(val(n,u),3)
        if u.startswith('도') and (float(n) in TURN_IMPLIED or float(n) in given):continue
        if v not in given and float(n) not in given:return False,f'번역 결과의 숫자 {n}{u}는 원문에 없습니다'
    return True,''
