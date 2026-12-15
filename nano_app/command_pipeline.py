#!/usr/bin/env python3
import json,re,socket,time,uuid,os,math
import requests
from robot_endpoint import current_robot

MODEL=os.environ.get("NANO_VLM_URL","http://127.0.0.1:8088/v1/chat/completions")
MODEL_LABEL=os.environ.get("NANO_VLM_MODEL_NAME","SmolVLM-500M")
ROBOT=("192.0.2.10",5566)
ALLOWED={"dock","undock","forward","back","left","right","turn_angle","stop","set_speed"}
SPEEDS={"slow","fast"}

SYSTEM='''You convert Korean or English TurtleBot commands into a tiny JSON action plan.
Return JSON only: {"steps":[...],"summary":"..."}.
Allowed steps:
{"action":"dock"}
{"action":"undock"}
{"action":"forward|back|left|right","duration":SECONDS,"speed":"slow|fast"}
{"action":"turn_angle","direction":"left|right","angle_deg":DEGREES,"speed":"slow"}
{"action":"stop"}
{"action":"set_speed","speed":"slow|fast"}
Rules:
- Preserve the user's action order.
- Korean 상/앞=forward, 하/뒤=back, 좌/왼쪽=left, 우/오른쪽=right.
- 느리게/천천히/L1 = slow. 빠르게/빨리/R1 = fast.
- If duration is omitted for motion, use 0.5 seconds.
- Maximum duration per motion step is 3 seconds.
- Angles in degrees are different from motion durations. For "좌로 90도 회전" use turn_angle,left,90 degrees. NEVER output left 0.5s for an angle request.
- "도킹해서 앞으로 3초간 빠르게 가" => dock, then forward 3 seconds fast.
- "언도킹하고 오른쪽으로 2초" => undock, then right 2 seconds using current/slow speed.
- Never invent navigation targets or distances.
'''

def is_stop_command(text):
    value=re.sub(r"\s+","",str(text).strip().lower().rstrip("!?., "))
    return value in {"잠깐만","잠깐","잠시만","잠시만요","잠깐만요","wait","🛑","✋","⛔","브레이크","브레이크!","가만히있어","가만있어","기다려","잠깐기다려","대기","서","거기서","거기서!","그자리에서","멈춰봐","잠깐멈춰","스톱","멈춰","멈춰줘","멈춰라","멈춰주세요","멈추세요","정지","정지해", "정지해주세요",
                     "중지","중단","취소","그만","그만해","그만하세요","비상정지","stop","halt","cancel"}

def _extract_json(s):
    s=s.strip()
    try:return json.loads(s)
    except Exception:
        m=re.search(r'\{.*\}',s,re.S)
        if not m: raise ValueError("no JSON")
        return json.loads(m.group(0))

def _reject_conflicting_dock_actions(steps):
    actions=[x.get("action") for x in steps if isinstance(x,dict)]
    if "dock" in actions and "undock" in actions:
        raise ValueError("dock/undock conflict: both actions in one plan")
    return steps

def _validate(raw,current_speed="slow"):
    if not isinstance(raw,dict) or not isinstance(raw.get("steps"),list):
        raise ValueError("expected steps array")
    if not 1<=len(raw["steps"])<=12:
        raise ValueError("invalid plan size")
    steps=[]; speed=current_speed if current_speed in SPEEDS else "slow"
    for x in raw.get("steps",[])[:12]:
        if not isinstance(x,dict): raise ValueError("invalid step")
        a=str(x.get("action","")).strip().lower()
        if a not in ALLOWED: raise ValueError("unsupported action")
        if a=="set_speed":
            sp=str(x.get("speed","")).lower()
            if sp in SPEEDS:
                speed=sp; steps.append({"action":"set_speed","speed":sp})
            else: raise ValueError("invalid speed")
        elif a=="turn_angle":
            direction=str(x.get("direction","")).lower()
            if isinstance(x.get("angle_deg"),bool): raise ValueError("invalid angle")
            try: angle=float(x.get("angle_deg"))
            except (ValueError,TypeError):raise ValueError("invalid angle")
            if direction not in {"left","right"} or not math.isfinite(angle) or not 1<=angle<=180: raise ValueError("invalid angle")
            steps.append({"action":"turn_angle","direction":direction,"angle_deg":angle,"speed":"slow"})
        elif a in {"forward","back","left","right"}:
            if isinstance(x.get("duration"),bool): raise ValueError("invalid duration")
            try: dur=float(x.get("duration",0.5))
            except (ValueError,TypeError): raise ValueError("invalid duration")
            if not math.isfinite(dur) or dur<=0: raise ValueError("invalid duration")
            dur=max(0.1,min(dur,3.0))
            sp=str(x.get("speed",speed)).lower()
            if sp not in SPEEDS: raise ValueError("invalid speed")
            steps.append({"action":a,"duration":dur,"speed":sp}); speed=sp
        else: steps.append({"action":a})
    if not steps: raise ValueError("empty plan")
    return _reject_conflicting_dock_actions(steps)

def fallback_plan(text,current_speed="slow"):
    t=text.lower().strip(); speed=current_speed
    if re.search(r"하지\s*마|가지\s*마|돌지\s*마|말고|금지|않|아니|don.t|do not|never|unless|만약|하면|가면|돌면|없으면|있으면|다면|라면|으면|때만|경우|안\s*(?:가|움직|돌|전진|후진|이동|돼|되)",t):
        raise ValueError("부정문 또는 조건부 명령은 확인 없이 실행하지 않습니다")
    if len(re.findall(r"\d+(?:\.\d+)?\s*초",t))>1:
        raise ValueError("시간이 다른 복합 명령은 한 동작씩 입력하세요")
    if any(w in t for w in ("빠르게","빨리","r1","turbo","fast")): speed="fast"
    if any(w in t for w in ("느리게","천천히","l1","slow")): speed="slow"
    dur=0.5
    m=re.search(r'(\d+(?:\.\d+)?)\s*초',t)
    if m: dur=max(.1,min(float(m.group(1)),3.0))
    found=[]
    pos=[]
    # Korean undock phrases contain the substring "도킹". Match and mask
    # undock first so the same text can never also become a dock step.
    masked=t
    for w in ("도킹 해제","도킹해제","언도킹","undock"):
        i=masked.find(w)
        if i>=0:
            pos.append((i,"undock"))
            masked=masked[:i]+(" "*len(w))+masked[i+len(w):]
            break
    patterns=[
      ("dock",("도킹","dock")),
      ("forward",("앞으로","전진","직진","위로"," 상 ","forward")),
      ("back",("뒤로","후진","아래로"," 하 ","back")),
      ("left",("왼쪽","좌회전"," 좌 ","left")),
      ("right",("오른쪽","우회전"," 우 ","right")),
      ("stop",("정지","멈춰","stop")),
    ]
    padded=" "+masked+" "
    for a,ws in patterns:
        for w in ws:
            i=padded.find(w)
            if i>=0: pos.append((i,a)); break
    for _,a in sorted(pos):
        if a in ("forward","back","left","right"): found.append({"action":a,"duration":dur,"speed":speed})
        else: found.append({"action":a})
    if not found and any(w in t for w in ("느리게","천천히","l1","빠르게","빨리","r1")):
        found=[{"action":"set_speed","speed":speed}]
    if not found: raise ValueError("명령을 해석하지 못했습니다")
    return _reject_conflicting_dock_actions(found)

# Motion intent gates: detect requests whose full condition cannot be faithfully
# represented by the time-based UDP robot bridge. Never truncate into 0.5 sec.
OPEN_ENDED=r"멈추라고\s*할\s*때까지|정지하라고\s*할\s*때까지|멈출\s*때까지|정지\s*명령\s*까지|until\s+(?:i\s+say\s+)?stop|계속\s*(?:뒤로|앞으로|가|움직)"
ANGLE=r"(?:\d+(?:\.\d+)?)\s*(?:도|degree|degrees)"
def semantic_guard(text):
    import re
    t=str(text).lower()
    if re.search(r"하지\s*마|가지\s*마|돌지\s*마|말고|금지|않|아니|don.t|do not|never|unless|만약|하면|가면|돌면|없으면|있으면|다면|라면|으면|때만|경우|안\s*(?:가|움직|돌|전진|후진|이동|돼|되)",t):
        return {"intent":"ambiguous_condition","status":"blocked","reason":"부정·조건·동시 동작 표현을 확실히 해석하지 못해 이동하지 않았습니다. 예: \"앞이 비어 있으면 앞으로 1m\", \"앞으로 1초 가고 왼쪽으로 30도\""}
    if re.search(r"날아|날라|점프|뛰어\s*올|계단|올라가|올라타|내려가|수영|헤엄|벽\s*뚫|밀어|당겨|들어\s*올|집어|옮겨|가져와|갖다\s*줘|열어|닫아|눌러|치워|fly|jump|stairs|climb|push|pull|pick\s*up|carry",t):
        return {"intent":"impossible","status":"blocked","reason":"TurtleBot4는 평지 주행·제자리 회전만 할 수 있어 이 동작은 실행하지 않았습니다."}
    # 2026-11-10: avoidance, continuous and distance commands are handled with sensors (chat_logic /
    # chat_parser / fusion_navigation); unparsed negation/conditionals above stay blocked as a safety net.
    return None

def parse_angle(text):
    t=str(text).lower()
    amount=re.search(ANGLE,t)
    if not amount:return None
    if not any(x in t for x in ('회전','돌아','돌려','돌아라','돌기','rotate','turn')):
        return None
    left=any(x in t for x in ('좌로','왼','좌회전','left'))
    right=any(x in t for x in ('우로','오른','우회전','right'))
    if left==right:return None
    degrees=float(re.search(r"[0-9]+(?:\.[0-9]+)?",amount.group(0)).group(0))
    if degrees<1 or degrees>180:return None
    return {"action":"turn_angle","direction":"left" if left else "right",
            "angle_deg":degrees,"speed":"slow"}

def _grounded_model_plan(steps, grounded):
    """Reject action, speed or duration invented by the model."""
    if len(steps)!=len(grounded):
        return False
    for supplied, reference in zip(steps,grounded):
        if supplied.get("action")!=reference.get("action"):
            return False
        action=reference["action"]
        if action in ("forward","back","left","right"):
            if abs(supplied.get("duration",0)-reference.get("duration",0))>0.02:
                return False
            if supplied.get("speed")!=reference.get("speed"):
                return False
        elif action=="set_speed":
            if supplied.get("speed")!=reference.get("speed"):
                return False
    return True


class Pipeline:
    def __init__(self):
        self.speed="slow"

    def plan(self,text):
        # 2026-11-10: deterministic multi-clause parser first (0 s); the VLM handles phrasing the
        # parser does not know, and its plan must pass a word/number evidence check against the text.
        from chat_parser import parse,ParseError,evidence_ok
        try:
            return parse(text,self.speed),"rule_parser"
        except ParseError as e:
            rule_error=str(e)
        # 2026-11-11: no VLM motor plans any more; unparsed text goes to chat_rewriter (handle()).
        raise ValueError(rule_error)

    def _request(self,step,wait_done=False):
        pre=self._preplan(step)
        if pre is not None:return pre
        if step.get("_note"):
            note=step.pop("_note");res=self._request_raw(step,wait_done)
            if isinstance(res,dict):res["message"]=note+" / "+str(res.get("message",""));res["preplanned"]=True
            return res
        return self._request_raw(step,wait_done)

    def _preplan(self,step):
        """2026-11-12: plan straight moves / turns against the current LiDAR so the robot never drives to a
        point where the gateway has to stop it (or where it can no longer turn). Returns a blocked reply or None.
        Gateway safety is unchanged; on a stale scan this is skipped and the gateway still guards."""
        a=step.get("action")
        if a not in ("move_distance","turn_angle") or step.get("_no_preplan"):return None
        try:
            import lidar_fusion as lf
            scan=lf.load_scan(1.0)
        except Exception:return None
        if a=="turn_angle":
            ok,g=lf.can_move("turn",scan)
            if ok:return None
            b=lf.back_off_for_turn(scan)
            hint=f" 뒤로 {max(b,0.05):.2f}m 물러나면 회전할 수 있습니다." if b is not None else " 뒤쪽도 막혀 있어 제자리 회전할 공간이 없습니다."
            return {"ok":False,"status":"blocked","action":"turn_angle","preplanned":True,
                    "message":f"회전하지 않았습니다: 주변 물체가 몸체와 {max(g,0):.2f}m (회전 여유 {lf.TURN_GAP:.2f}m 필요)."+hint}
        want=float(step.get("distance_m",0))
        allowed,info=lf.plan_straight(want,scan,keep_turn_room=not step.get('_no_turn_room'))
        side="앞" if want>=0 else "뒤"
        if abs(allowed)<0.10:   # gateway rejects segments shorter than 0.10 m
            why=(f"{side}쪽 물체까지 몸체 여유가 {max(info['path_gap'],0):.2f}m뿐이라" if info["reason"]=="경로 정지여유"
                 else f"더 가면 옆 물체 때문에 회전할 공간이 없어져서")
            b=lf.back_off_for_turn(scan) if info["turn_now"]<lf.PLAN_TURN_GAP else None
            hint=f" (지금 회전 여유 {max(info['turn_now'],0):.2f}m — 뒤로 {max(b,0.05):.2f}m 물러나면 회전 가능)" if b else ""
            return {"ok":False,"status":"blocked","action":"move_distance","preplanned":True,
                    "message":f"이동하지 않았습니다: {why} 더 갈 수 없습니다 (정지 목표 여유 {lf.PLAN_STOP_GAP:.2f}m).{hint}"}
        if abs(allowed)<abs(want)-0.005:
            step["distance_m"]=allowed
            step["_note"]=(f"요청 {abs(want):.2f}m → {abs(allowed):.2f}m만 이동 계획 ("
                           +(f"{side}쪽 물체 앞 {lf.PLAN_STOP_GAP:.2f}m에서 멈춤" if info["reason"]=="경로 정지여유" else "회전할 공간을 남김")+")")
        return None

    def _request_raw(self,step,wait_done=False):
        step={k:v for k,v in step.items() if not k.startswith("_")}
        if step.get("action") in ("stop","halt"):
            self.cancel_generation=getattr(self,"cancel_generation",0)+1
        req=dict(step); req["id"]=uuid.uuid4().hex[:10]
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); sock.settimeout(1.5)
        try:
            destination=current_robot()
            sock.sendto(json.dumps(req).encode(),destination)
            deadline=time.monotonic()+((max(3.0,min(7.0,float(step.get("duration",0.5))+2.5)) if step.get("action") in ("forward","back","left","right") else 18 if step.get("action")=="turn_angle" else 100 if step.get("action")=="dock" else min(90.0,abs(float(step.get("distance_m",0)))/0.045+10) if step.get("action")=="move_distance" else 50) if wait_done else 2.0)
            latest=None
            while time.monotonic()<deadline:
                try:data,peer=sock.recvfrom(4096)
                except socket.timeout:
                    if latest is not None and not wait_done:return latest
                    continue
                if peer!=destination: continue
                obj=json.loads(data.decode("utf-8"))
                if obj.get("id")!=req["id"]: continue
                latest=obj
                if not wait_done or obj.get("status") in ("done","error","rejected","blocked"): return obj
            if wait_done:
                return {"ok":False,"status":"timeout",
                        "message":"robot completion timeout",
                        "last_response":latest}
            return latest or {"ok":False,"status":"timeout","message":"robot response timeout"}
        finally:sock.close()

    def handle(self,text):
        """2026-11-11: deterministic pipeline first; if it does not understand the sentence, the VLM rewrites it into a
        canonical command sentence (chat_rewriter) which runs through the same deterministic + LiDAR-gated path once."""
        if getattr(self,"_in_handle",False) or is_stop_command(text):return self._handle_core(text)
        self._in_handle=True
        try:
            r=self._handle_core(text)
            if self._not_understood(r):r=self._rewrite_and_run(text,r)
            return r
        finally:self._in_handle=False

    @staticmethod
    def _not_understood(r):
        if any(k in str(r.get("reply","")) for k in ("최대","만 허용","이하만","까지만 실행")):return False   # understood, refused by a limit
        return (r.get("action")=="intent" and not r.get("executed") and r.get("intent")!="impossible_done") or \
               (r.get("action")=="sequence" and not r.get("executed") and any(k in str(r.get("reply","")) for k in ("해석하지 못했습니다","동작을 찾지 못했습니다")))

    def _rewrite_and_run(self,text,first):
        import chat_rewriter,re as _re
        prog=getattr(self,"progress",None) or (lambda s:None)
        prog("문장 해석 중 (VLM) …")
        try:rw=chat_rewriter.rewrite(text)
        except Exception as e:
            first["reply"]=first.get("reply","")+"\n(VLM 문장 해석도 실패: "+str(e)[:80]+")";return first
        und=rw["understood"];canon=rw["text"]
        head=f"이해: {und}" if und else "이해: (요약 없음)"
        if rw["type"]=="chat":
            return {"action":"chat","planner":"chat_rewriter","executed":False,"motion_enabled":False,"blocked_by":[],"reply":canon or "네."}
        if rw["type"]=="unsupported":
            return {"action":"unsupported","planner":"chat_rewriter","executed":False,"motion_enabled":False,"understood":und,
                    "blocked_by":[rw["reason"] or "지원하지 않는 동작"],
                    "reply":head+"\n실행 불가: "+(rw["reason"] or "로봇이 할 수 없는 동작입니다.")+(f"\n대신 할 수 있는 명령: \"{canon}\"" if canon else "")}
        if rw["type"]=="question":
            q=canon or text
            try:
                if _re.search(r"배터리|battery|충전\s*(?:상태|얼마)",q):
                    st=self._request({"action":"status"},False)
                    ans=f"배터리 {st.get('battery_percent')}%"+(" (도킹 중)" if st.get("is_docked") else "")
                elif _re.search(r"뒤에|뒤쪽|뒤편|behind",q) and _re.search(r"있|보|뭐|what",q):
                    ans="카메라가 앞에만 있어서 뒤쪽은 볼 수 없어. \"뒤돌아\" 한 다음 다시 물어봐 줘. (LiDAR 기준 뒤 거리는 \"뒤에 장애물 있어?\"로 확인 가능)"
                else:
                    from vision_qa import answer
                    ans=answer(q)["answer"]
            except Exception as e:ans="답변 실패: "+str(e)[:120]
            return {"action":"question","planner":"chat_rewriter+vqa","executed":False,"motion_enabled":False,"blocked_by":[],"reply":head+"\n"+ans}
        ok,why=chat_rewriter.numbers_ok(text,canon)
        if ok and not _re.search(r"^왜\s*멈췄어",canon):ok,why=chat_rewriter.negation_ok(text,canon)
        if ok:ok,why=chat_rewriter.intent_ok(text,canon)
        if ok and is_stop_command(canon) and not _re.search(r"멈|정지|서|그만|스톱|stop|halt|기다|잠깐|중지|취소|가만|브레이크|brake|🛑|✋|⛔",str(text),_re.I):
            return {"action":"unsupported","planner":"chat_rewriter","executed":False,"motion_enabled":False,"understood":und,
                    "blocked_by":["해석 불확실"],"reply":head+"\n실행 불가: 이 요청을 로봇 동작으로 바꾸지 못했습니다."}
        if not canon or not ok:
            return {"action":"intent","planner":"chat_rewriter","executed":False,"motion_enabled":False,"blocked_by":[why or "빈 번역"],
                    "reply":head+f"\n표준 명령 \"{canon}\"으로 바꿨지만 실행하지 않았습니다: "+(why or "번역 결과 없음")}
        prog(f"해석: \"{canon}\" 실행 중 …")
        r=self._handle_core(canon)
        r["rewritten"]=canon;r["understood"]=und
        if self._not_understood(r):
            r["reply"]=head+f"\n표준 명령 \"{canon}\"으로 바꿨지만 해석 경로에서 실패: "+r.get("reply","");return r
        r["reply"]=head+f" → \"{canon}\"\n"+r.get("reply","");r["planner"]=str(r.get("planner"))+"+chat_rewriter";return r

    def _handle_core(self,text):
        # Stop must never wait for image-model inference or its timeout.
        if is_stop_command(text):return self._handle_simple(text)
        # 2026-11-10: "왜 멈췄어" / "최근 기록" -> gateway event log (read-only).
        import re as _re0
        if _re0.search(r"왜\s*(?:멈|정지|중단|섰|안\s*(?:움직|가|돌|돼|되))|(?:멈춘|정지한|선|안\s*간)\s*(?:이유|원인)|최근\s*(?:기록|로그|이벤트|명령)|거부\s*(?:이유|로그)|why\s+(?:did\s+(?:it|you)\s+)?stop",str(text),_re0.I):
            return self.explain_events()
        # 2026-11-10: negation / conditional (sensor-checked) / avoidance navigation.
        import chat_logic
        try:pre=chat_logic.preprocess(text)
        except chat_logic.Unsupported as e:
            return {"action":"intent","executed":False,"motion_enabled":False,"blocked_by":[str(e)],"reply":str(e)}
        if pre and pre[0]=="stop":
            r=self._request({"action":"stop"},False)
            return {"action":"stop","planner":"negation","executed":bool(r.get("ok")),"motion_enabled":True,
                    "blocked_by":[],"reply":pre[1]}
        if pre and pre[0]=="text":
            r=self.handle(pre[1]);r["reply"]="(부정 제외 → \""+pre[1]+"\")\n"+r.get("reply","");return r
        if pre and pre[0]=="cond":
            _,cond,then,other=pre
            try:ok,why=chat_logic.evaluate(cond,self)
            except Exception as e:
                return {"action":"condition","executed":False,"motion_enabled":False,"blocked_by":[str(e)],
                        "reply":"조건을 확인하지 못해 실행하지 않았습니다: "+str(e)}
            branch=then if ok else other
            if not branch:
                return {"action":"condition","executed":False,"motion_enabled":True,"blocked_by":[],
                        "reply":"조건 확인: "+why+"\n→ 실행할 동작 없음"}
            r=self.handle(branch);r["reply"]="조건 확인: "+why+"\n→ \""+branch+"\"\n"+r.get("reply","");return r
        import chat_parser as _cp
        text=_cp.normalize(text)
        from visual_approach import _NOUN as _VN0
        if _re0.search(r"우회|(?:"+_VN0+r")\s*(?:을|를)?\s*돌아서\s+\S+(?:으로|로|까지)",str(text)):
            text=_re0.sub(r"우회해서|우회하여|우회해|(?<=\S)\s*(?:을|를)?\s*돌아서"," 피해서",str(text),count=1)
        # 2026-11-11: questions never go to the motion parser ("앞에 뭐 있어?" was 0.3 m forward).
        if _re0.search(r"뭐|무엇|무슨|몇|얼마|어디|어딨|어때|어떤|어떻게|누구|해도\s*(?:돼|되)|되나|될까|있어\s*\?|있니|있나요?\??$|보여\s*\?|^(?:what|where|how|is|are|do|does|can)\b",str(text),_re0.I) \
           and not _re0.search(r"찾아|찾고|가\s*(?:줘|봐|볼래)|이동|돌아",str(text)):
            return {"action":"intent","planner":"question_gate","executed":False,"motion_enabled":False,"blocked_by":["질문"],"reply":"질문으로 판단"}
        seq=self.sequence(text)
        if seq is not None:return seq
        # 2026-11-11: "360도 돌면서 옷 안 걸려 있는 의자를 찾아 그 앞으로 가" -> rotate-and-search, then approach.
        import object_search
        sg=object_search.parse(text)
        if sg:return self.search(sg)
        import re as _re
        # 2026-11-10: "받침대까지 가서 오른쪽으로 180도 회전" -> approach first, then run the rest.
        m=_re.match(r"^\s*(.+?(?:가서|가고(?:\s*나서)?|간\s*(?:다음|후|뒤)에?|이동해서|이동하고|이동한\s*(?:다음|후)에?|접근해서|접근하고|접근한\s*(?:다음|후)에?|도착하면|도착해서|도착하고|도착한\s*(?:다음|후)에?|다가가서))\s*,?\s*(?:그리고|그\s*다음에?|then)?\s*(.+)$",str(text))
        if m and not _re.search(r"피해|피하",m.group(1)):
            first,rest=m.group(1).strip(),m.group(2).strip()
            import chat_parser
            plain=False
            if _re.search(r"\d",first):          # "앞으로 2초 가고 ..." is a plain motion, not an object goal
                try:chat_parser.parse(first);plain=True
                except Exception:pass
            from visual_approach import parse_visual_goal
            visual=None if plain else parse_visual_goal(first)
            if visual is not None:
                r1=self._handle_simple(first)
                if not r1.get("safety_pass"):
                    r1["reply"]=r1.get("reply","")+"\n→ 도착하지 못해 다음 동작(\""+rest+"\")은 실행하지 않았습니다.";return r1
                if getattr(self,"progress",None):self.progress("도착 → 다음 동작: "+rest)
                r2=self.handle(rest)
                r2["reply"]=r1.get("reply","")+"\n\n[다음 동작] \""+rest+"\"\n"+r2.get("reply","")
                r2["executed"]=bool(r1.get("executed") or r2.get("executed"));return r2
        # 2026-11-10: "옆으로 비켜" / "장애물 피해서 옆으로" (no destination) -> sidestep to the freer side.
        if _re.search(r"비켜|비키|옆으로\s*(?:피해|피하|빠져|이동)|step\s+aside",str(text),_re.I) and not _re.search(r"(?:까지|향해|로\s*가|으로\s*가)",str(text).split("피해")[-1] if "피해" in str(text) else ""):
            return self.sidestep(text)
        from visual_approach import _NOUN as _VN
        if _re.search(r"우회|(?:"+_VN+r")\s*(?:을|를)?\s*돌아서\s+\S+(?:으로|로|까지)",str(text)):
            text=_re.sub(r"우회해서|우회하여|우회해|(?<=\S)\s*(?:을|를)?\s*돌아서"," 피해서",str(text),count=1)
        if _re.search(r"피해|피하고|피하면서|avoid|go\s+around|around\s+the",str(text),_re.I):
            import fusion_navigation
            mrest=_re.match(r"^(.*?(?:피해|피하)\S*\s.*?(?:가고|가서|이동해서|이동하고|도착하면|도착해서))\s+(.+)$",str(text))
            if mrest:                                  # "정수기까지 장애물 피해서 가고 왼쪽으로 돌아"
                r1=self._handle_core(_re.sub(r"(?:가고|가서|이동해서|이동하고|도착하면|도착해서)$","가",mrest.group(1)))
                if not r1.get("safety_pass"):return r1
                r2=self._handle_core(mrest.group(2));r2["reply"]=r1.get("reply","")+"\n\n[다음 동작] \""+mrest.group(2)+"\"\n"+r2.get("reply","")
                r2["executed"]=True;return r2
            goal=fusion_navigation.parse_goal(text)
            if goal is None and _re.search(r"\d|앞으로|뒤로",str(text)):
                return {"action":"unsupported","executed":False,"motion_enabled":False,"blocked_by":["목적지 없는 회피 주행"],
                        "reply":"장애물을 피하는 주행은 카메라로 볼 수 있는 목적지 물체가 있어야 합니다(예: \"장애물 피해서 문으로 가\"). 그냥 \"앞으로 2m\"라고 하면 장애물 앞에서 멈춥니다."}
            if goal is None:
                return {"action":"intent","executed":False,"motion_enabled":False,"blocked_by":["목적지 없음"],
                        "reply":"피해서 어디로 갈지 목적지를 말해 주세요. 예: \"사람 피해서 문으로 가\""}
            res=fusion_navigation.run(text,self,getattr(self,"progress",None) or (lambda s:None),goal)
            return {"action":"fusion_navigation","executed":res.get("executed"),"motion_enabled":True,
                    "safety_pass":res["status"]=="arrived","blocked_by":[] if res["status"]=="arrived" else [res.get("reason","")],
                    "reply":"카메라+LiDAR+Nav2 자율주행: "+("도착" if res["status"]=="arrived" else "중단")+"\n"+"\n".join(res.get("log",[]))}
        return self._handle_simple(text)

    def sequence(self,text):
        """2026-11-11: "오른쪽으로 90도 돌고 의자로 가", "1m 앞으로 가서 의자 찾아": when a multi-clause command mixes plain
        motions with camera clauses (object approach / search / avoidance), run the clauses one by one through handle()
        and stop at the first clause that does not finish."""
        import chat_parser as _cp,object_search,re as _re
        from visual_approach import parse_visual_goal
        if _re.search(r"피해|피하",str(text)):return None
        parts=[c.strip() for c in _cp.SPLIT.split(_cp.VERB_END.sub(r"\1 ⏎ ",str(text))) if c and c.strip()]
        if len(parts)<2:return None
        special=lambda c:bool(object_search.parse(c) or _re.search(r"비켜|비키",c) or parse_visual_goal(_re.sub(r"(가|가고|가서|이동해서|갔다가|갔다)$","가",c)))
        if not any(special(c) for c in parts):return None
        if object_search.parse(text):return None          # "의자 찾아서 가서 왼쪽으로 돌아": search handles its own rest
        replies=[];executed=False;last={}
        for i,c in enumerate(parts):
            c2=_re.sub(r"(?:가고|가서|이동해서|이동하고|갔다가|갔다)$","가",c);c2=_re.sub(r"^(?:거기서|거기에서|그\s*다음에?|그리고|또|이어서)\s*","",c2)
            c2=_re.sub(r"(?:비켜주고|비키고|비켜서)$","비켜",c2);c2=_re.sub(r"(?:빠지고|물러나고)$","빠져",c2);c2=_re.sub(r"돌고$","돌아",c2);c2=_re.sub(r"하고$","해",c2)
            if getattr(self,"progress",None) and i:self.progress(f"[{i+1}/{len(parts)}] \"{c2}\"")
            r=self.handle(c2);last=r;executed=executed or bool(r.get("executed"))
            replies.append(f"[{i+1}/{len(parts)}] \"{c2}\"\n"+r.get("reply",""))
            ok=r.get("safety_pass",r.get("executed",False)) or r.get("action")=="stop"
            if not ok:
                if i<len(parts)-1:replies.append("→ 이 단계가 끝나지 않아 나머지(\""+" / ".join(parts[i+1:])+"\")는 실행하지 않았습니다.")
                break
        out=dict(last);out.update({"action":"sequence","executed":executed,"reply":"\n\n".join(replies)});return out

    def search(self,goal):
        import object_search
        found,arrived,log,moved=object_search.run(goal,self,getattr(self,"progress",None) or (lambda s:None))
        ok=found and arrived is not False
        r={"action":"object_search","target":goal["target"],"planner":"camera_vlm+lidar","executed":moved,"motion_enabled":True,
           "safety_pass":ok,"blocked_by":[] if ok else [log[-1] if log else "찾지 못함"],
           "reply":"회전 탐색: \""+goal["object_text"]+"\" "+("발견" if found else "못 찾음")+
                   (" → 도착" if arrived else " → 접근 중단" if arrived is False else "")+"\n"+"\n".join(log)}
        if ok and goal.get("rest"):
            r2=self.handle(goal["rest"]);r2["reply"]=r["reply"]+"\n\n[다음 동작] \""+goal["rest"]+"\"\n"+r2.get("reply","")
            r2["executed"]=bool(moved or r2.get("executed"));return r2
        return r

    def sidestep(self,text):
        import lidar_fusion as lf,re as _re
        t=str(text)
        why="요청한 방향"
        if _re.search(r"왼|좌측|left",t):side="왼쪽"
        elif _re.search(r"오른|우측|right",t):side="오른쪽"
        else:
            why="LiDAR 기준 더 넓은 쪽"
            sec=lf.sectors()
            free=lambda k:min([v for v in (sec.get(k),sec.get(k+" 앞")) if v is not None] or [12.0])
            side="왼쪽" if free("왼쪽")>=free("오른쪽") else "오른쪽"
        other="오른쪽" if side=="왼쪽" else "왼쪽"
        plan=f"{side}으로 90도 돌고 40cm 가고 {other}으로 90도 돌아"
        r=self._handle_simple(plan)
        r["reply"]=f"옆으로 비키기: {why}({side})으로 0.4m 이동 → \"{plan}\"\n"+r.get("reply","");return r

    def explain_events(self,n=12):
        r=self._request({"action":"events","n":n},False)
        evs=r.get("events") if r.get("ok") else None
        if evs is None:
            return {"action":"events","executed":False,"motion_enabled":True,"blocked_by":[],
                    "reply":"게이트웨이 기록을 받지 못했습니다 (게이트웨이 업데이트 필요?): "+str(r.get("message",""))}
        lines=[];last_block=None
        for e in evs:
            t=time.strftime("%H:%M:%S",time.localtime(e.get("wall",0)))
            gap=("" if "front_gap" not in e else f" [앞 {e['front_gap']}m·뒤 {e['rear_gap']}m·회전 {e['turn_gap']}m]") if "scan" not in e else " [LiDAR 끊김]"
            if e.get("kind")=="request":
                arg=" ".join(f"{k}={e[k]}" for k in ("distance_m","distance","duration","angle_deg","direction") if e.get(k) is not None)
                lines.append(f"{t} → {e.get('action')} {arg}".rstrip())
            else:
                bad=e.get("ok") is False or e.get("status") in ("blocked","error","timeout")
                lines.append(f"{t} {'✗' if bad else '✓'} {e.get('action') or ''} {e.get('status') or ''}: {e.get('message') or ''}{gap}")
                if bad:last_block=lines[-1]
        head=("가장 최근 중단/거부: "+last_block) if last_block else "최근 기록에 거부·중단이 없습니다."
        return {"action":"events","executed":False,"motion_enabled":True,"blocked_by":[],
                "reply":head+"\n\n최근 게이트웨이 기록 (몸체 기준 여유거리):\n"+"\n".join(lines[-n:])}

    def _handle_simple(self,text):
        if is_stop_command(text):
            response=self._request({"action":"stop"},False)
            okay=bool(response.get("ok"))
            return {"action":"stop","planner":"immediate_stop",
                    "executed":okay,"motion_enabled":True,
                    "safety_pass":okay,"blocked_by":[] if okay else
                    [str(response.get("message","no robot acknowledgment"))],
                    "reply":"정지 요청: "+str(response.get("message",response.get("status","응답 없음")))}
        generation=getattr(self,"cancel_generation",0)
        unsupported=semantic_guard(text)
        if unsupported is not None:
            return {'action':'intent','intent':unsupported['intent'],
                'planner':'semantic_safety_gate','executed':False,
                'motion_enabled':False,'blocked_by':[unsupported['reason']],
                'reply':unsupported['reason']}
        # 2026-11-10: "의자 향해 전진" -> camera VLM grounding + LiDAR-guarded approach.
        from visual_approach import parse_visual_goal
        visual=parse_visual_goal(text)
        if visual is not None:
            from visual_approach import run as approach
            arrived,log=approach(text,visual,self,getattr(self,"progress",None) or (lambda s:None))
            return {"action":"visual_approach","target":visual[0],"planner":"camera_vlm+lidar",
                    "executed":any("완료" in x or "전진" in x for x in log),"motion_enabled":True,
                    "safety_pass":arrived,"blocked_by":[] if arrived else [log[-1]],
                    "reply":("카메라+LiDAR 접근: "+visual[0]+" "+("도착" if arrived else "중단")+"\n"+"\n".join(log))}
        # Check the read-only robot status before model inference or any
        # motor request. A disconnected robot must never receive a queued
        # command if it reconnects while a slow model is responding.
        try:
            state=self._request({"action":"status"},False)
        except OSError as exc:
            state={"ok":False,"message":str(exc)}
        if not state.get("ok"):
            reason=state.get("message","TurtleBot4 unreachable")
            return {"action":"connection","planner":"read_only_preflight",
                    "executed":False,"safety_pass":False,"motion_enabled":False,
                    "blocked_by":["TurtleBot4 연결 끊김: "+str(reason)],
                    "reply":"TurtleBot4 연결 끊김 ("+current_robot()[0]+"). "
                            "로봇에 주행 명령을 보내지 않았습니다. "
                            "전원과 네트워크 연결을 확인하세요. ["+str(reason)+"]"}
        try: steps,planner=self.plan(text)
        except ValueError as e:
            return {"action":"intent","planner":"parse","executed":False,"motion_enabled":False,
                    "blocked_by":[str(e)],"reply":"명령을 실행하지 않았습니다: "+str(e)}
        if getattr(self,"cancel_generation",0)!=generation:
            return {"executed":False,"safety_pass":False,"motion_enabled":False,
                    "blocked_by":["계획 대기 중 정지 요청"],"reply":"정지 요청으로 대기 중인 주행 계획을 취소했습니다."}
        steps=_reject_conflicting_dock_actions(steps)
        results=[]; executed=False
        for s in steps:
            if getattr(self,"cancel_generation",0)!=generation:
                results.append({"ok":False,"status":"blocked","message":"사용자가 취소했습니다."})
                break
            a=s["action"]
            if a=="set_speed":
                self.speed=s["speed"]; results.append({"ok":True,"action":a,"message":"speed="+self.speed}); continue
            if a in ("forward","back","left","right"):
                if "speed" not in s:s["speed"]=self.speed
                self.speed=s["speed"]
                res=self._request(s,True); results.append(res)
                if not res.get("ok") or res.get("status")!="done":
                    self._request({"action":"halt"},False)
                    break
                executed=True
            elif a=="turn_angle":
                res=self._request(s,True);results.append(res)
                if not res.get("ok") or res.get("status")!="done":break
                executed=True
            elif a=="move_distance":
                res=self._request(s,True); results.append(res)
                if not res.get("ok") or res.get("status")!="done":
                    self._request({"action":"halt"},False);break
                executed=True
            elif a=="continuous":
                # repeated 1 s LiDAR-gated segments until an obstacle, a stop request, or max_s
                t0=time.monotonic();n=0;why="최대 시간 도달"
                while time.monotonic()-t0<float(s.get("max_s",30)):
                    if getattr(self,"cancel_generation",0)!=generation:why="정지 요청";break
                    res=self._request({"action":s["dir"],"duration":1.0,"speed":s.get("speed",self.speed)},True)
                    if not res.get("ok") or res.get("status")!="done":why=str(res.get("message","LiDAR 정지"));break
                    n+=1;executed=True
                    if getattr(self,"progress",None):self.progress(f"계속 {('전진' if s['dir']=='forward' else '후진')} {n}초 …")
                self._request({"action":"halt"},False)
                results.append({"ok":True,"status":"done","action":"continuous","message":f"{n}초 이동 후 종료: {why}"})
            elif a in ("dock","undock"):
                if a=="dock":
                    st=self._request({"action":"status"},False)
                    if st.get("ok") and st.get("is_docked") is False and not st.get("dock_visible"):
                        import dock_search
                        try:
                            dlog=dock_search.find(self,getattr(self,"progress",None) or (lambda m:None));executed=True
                            results.append({"ok":True,"status":"done","action":"dock_search","message":" / ".join(dlog[-4:]) or "도크 확인"})
                        except dock_search.NotFound as e:
                            self._request({"action":"halt"},False)
                            results.append({"ok":False,"status":"blocked","action":"dock_search","message":str(e)});break
                res=self._request(s,True); results.append(res)
                if not res.get("ok") or res.get("status")!="done": break
                executed=True
            elif a=="stop":
                res=self._request(s,False); results.append(res); executed=bool(res.get("ok"))
        summary=" → ".join(
          (f"{x['action']} {x.get('duration','')}s {x.get('speed','')}".strip() if x["action"] in {"forward","back","left","right"} else
           f"{x['direction']} {x['angle_deg']} degrees" if x["action"]=="turn_angle" else
           (f"{x['distance_m']:+.2f}m" if x["action"]=="move_distance" else f"계속 {x['dir']}" if x["action"]=="continuous" else
            "speed="+x["speed"] if x["action"]=="set_speed" else x["action"])) for x in steps)
        # A STARTED acknowledgment is not proof of completion.
        ok=all(x.get("ok",False) and x.get("status","done")=="done"
               for x in results) if results else False
        detail="\n".join(f"- {x.get('action')}: {x.get('message',x.get('status',''))}" for x in results)
        return {"action":"plan","steps":steps,"planner":planner,"executed":executed,"motion_enabled":True,
                "safety_pass":ok,"blocked_by":[] if ok else [x.get("message","blocked") for x in results
                    if not x.get("ok") or x.get("status","done")!="done"],
                "reply":f"계획: {summary}\n실행: {'완료' if ok else '중단됨'}\n{detail}"}
