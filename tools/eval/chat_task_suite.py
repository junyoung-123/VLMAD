"""Chat-driving task suite (2026-11-11). NO ROBOT MOTION.

Runs every command through the real Nano CommandPipeline.handle() (rule parser, VLM fallback planner,
compound/condition/search routing) with the robot gateway replaced by a recorder. Camera approach /
search / Nav2 are replaced by recorders too, so only the *decision* is tested: which gateway steps
or behaviours a chat sentence turns into.

Run on the Nano:  cd ~/nano_app && python3 chat_task_suite.py [-v] [filter]
Expected: tokens joined by " | ", alternatives separated by " || ", "*" = any target.
  M+1.00 move_distance | F3s/B2s/L1s/R1s timed | TL90/TR10 turn_angle | STOP | DOCK | UNDOCK
  GO:target[:side] camera approach | NAV:target Nav2 | SEARCH:target[:side][+go] rotate-search | EVENTS | X = no motion
"""
import json,re,sys,time
sys.path.insert(0,'.')
import command_pipeline as cp,vision_qa,visual_approach as va,object_search as osr,fusion_navigation as fn,chat_logic,dock_search

CASES=r"""
# --- forward / back
앞으로 1m 가 => M+1.00
앞으로1미터 => M+1.00
1미터 전진 => M+1.00
50cm 앞으로 => M+0.50
앞으로 50센티 => M+0.50
전진 30cm => M+0.30
앞으로 가 => M+0.30
조금 앞으로 => M+0.20
살짝 전진 => M+0.20
뒤로 1m => M-1.00
뒤로 50cm빼 => M-0.50
후진 20cm => M-0.20
뒤로 가 => M-0.30
조금 뒤로 => M-0.20
앞으로 3초 => F3s
3초 전진 => F3s
뒤로 2초 => B2s
앞으로 1.5m 가줘 => M+1.50
앞으로 0.5미터만 => M+0.50
앞으로 2m 이동해 => M+2.00
앞으로 5m => M+2.50 | M+2.50
직진 1m => M+1.00
쭉 앞으로 1m 가 => M+1.00
빠르게 앞으로 1m => M+1.00
천천히 뒤로 30cm => M-0.30
앞으로 쭉 가봐 => M+0.30
앞으로 한 걸음 => M+0.30 || M+0.20
앞으로 한 발짝만 => M+0.20 || M+0.30
일미터 앞으로 => M+1.00
오십센티 뒤로 => M-0.50
앞으로 1미터 50 => M+1.50
# --- turns
오른쪽 10도돌아 => TR10
왼쪽으로 90도 회전 => TL90
오른쪽으로 45도 => TR45
왼쪽 30도 => TL30
우로 30도 => TR30
좌로 15도 => TL15
오른쪽으로 돌아 => TR90
왼쪽으로 돌아 => TL90
회전해 => TL90
조금 돌아 => TL30
오른쪽으로 살짝 돌아 => TR30
뒤돌아 => TL180
유턴 => TL180
반바퀴 => TL180
한바퀴 돌아 => TL180 | TL180
오른쪽으로 한바퀴 => TR180 | TR180
360도 회전 => TL180 | TL180 || TR180 | TR180
시계방향으로 90도 => TR90
반시계방향으로 90도 => TL90
오른쪽으로 90도 돌아줘 => TR90
90도 오른쪽 => TR90
왼쪽으로 1초 회전 => L1s
오른쪽으로 180도 회전 => TR180
직각으로 왼쪽 => TL90
구십도 오른쪽 => TR90
삼십도 왼쪽 => TL30
오른쪽 봐 => TR90
뒤 돌아봐 => TL180
왼쪽으로 고개 돌려 => TL90
# --- compound
앞으로 1m 가고 오른쪽으로 90도 돌아 => M+1.00 | TR90
오른쪽으로 90도 돌고 50cm 가 => TR90 | M+0.50
앞으로 1m 가서 왼쪽으로 돌아 => M+1.00 | TL90
1m 전진 후 오른쪽 90도 회전 => M+1.00 | TR90
앞으로 50cm, 뒤로 50cm => M+0.50 | M-0.50
왼쪽으로 90도 돌고 1m 가고 오른쪽으로 90도 돌아 => TL90 | M+1.00 | TR90
앞으로 1m 갔다가 돌아와 => M+1.00 | M-1.00 || M+1.00 | TL180 | M+1.00 || M+1.00 | TR180 | M+1.00
2미터 앞으로 갔다가 다시 와 => M+2.00 | M-2.00 || M+2.00 | TL180 | M+2.00 || M+2.00 | TR180 | M+2.00
1m 정사각형 그려 => M+1.00 | TL90 | M+1.00 | TL90 | M+1.00 | TL90 | M+1.00 | TL90 || M+1.00 | TR90 | M+1.00 | TR90 | M+1.00 | TR90 | M+1.00 | TR90
앞으로 1m 두번 => M+1.00 | M+1.00
오른쪽으로 90도 두 번 돌아 => TR90 | TR90 || TR180
앞으로 30cm 가고 멈춰 => M+0.30 || M+0.30 | STOP
한 바퀴 돌고 와 => TL180 | TL180 || TR180 | TR180
# --- stop / negation
멈춰 => STOP
정지 => STOP
스톱 => STOP
그만 => STOP
잠깐 멈춰 => STOP
앞으로 가지 마 => STOP
움직이지 마 => STOP
앞으로 가지 말고 뒤로 30cm => M-0.30
# --- dock
도킹해 => DOCK
충전하러 가 => DOCK
충전해 => DOCK
언도킹 => UNDOCK
도크에서 나와 => UNDOCK
충전기에서 빠져나와 => UNDOCK
언도킹하고 앞으로 1m => UNDOCK | M+1.00
# --- object approach (camera + LiDAR)
의자로 가 => GO:chair
의자 앞까지 가 => GO:chair
의자까지 이동 => GO:chair
의자 쪽으로 가 => GO:chair
의자한테 가 => GO:chair
저기 의자로 가줘 => GO:chair
의자 향해 전진 => GO:chair
의자에 다가가 => GO:chair
의자 옆으로 가 => GO:chair
테이블까지 천천히 가 => GO:table
가까운 의자로 가 => GO:chair:near
제일 먼 의자로 가 => GO:chair:far
왼쪽 의자로 가 => GO:chair:left
오른쪽에 있는 의자로 가 => GO:chair:right
가운데 의자로 가 => GO:chair:center
옷 안 걸려있는 의자로 가 => GO:chair:attr:옷 안 걸려있는
옷걸린 의자까지 가 => GO:chair:attr:옷걸린
두 의자 중에 옷 안걸려있는 의자 앞으로 가 => GO:chair:attr:옷 안걸려있는
소화기 앞까지 이동 => GO:fire extinguisher
사람한테 가 => GO:person
문으로 가 => GO:door
책상 앞으로 가 => GO:desk
빨간 가방으로 가 => GO:red bag
쓰레기통까지 가 => GO:trash can
냉장고 앞으로 이동 => GO:refrigerator
화분 근처로 가 => GO:plant
go to the chair => GO:chair
approach the person => GO:person
의자로 가서 오른쪽으로 90도 돌아 => GO:chair | TR90
받침대까지 가서 오른쪽으로 180도 회전 => GO:* | TR180
소화기까지 가서 뒤로 30cm => GO:fire extinguisher | M-0.30
오른쪽으로 90도 돌고 의자로 가 => TR90 | GO:chair
문 앞까지 가서 멈춰 => GO:door || GO:door | STOP
# --- rotate-and-search
360도 돌면서 옷 안걸려 있는 의자를 찾아 그 앞으로 가 => SEARCH:chair:attr:옷 안걸려 있는+go
주변 둘러보면서 소화기 찾아서 가 => SEARCH:fire extinguisher+go
의자 찾아 => SEARCH:chair
사람 찾아봐 => SEARCH:person
돌면서 가방 찾아 => SEARCH:bag
의자 찾아서 가서 왼쪽으로 돌아 => SEARCH:chair+go | TL90
find the chair => SEARCH:chair
소화기 보일 때까지 돌아 => SEARCH:fire extinguisher
의자 나올 때까지 회전 => SEARCH:chair
1m 앞으로 가서 의자 찾아 => M+1.00 | SEARCH:chair
# --- avoidance
사람 피해서 문으로 가 => NAV:door
장애물 피해서 의자까지 가 => NAV:chair
옆으로 비켜 => TL90 | M+0.40 | TR90 || TR90 | M+0.40 | TL90
오른쪽으로 비켜 => TR90 | M+0.40 | TL90
# --- conditions (condition forced true in this suite)
앞이 비어 있으면 앞으로 1m 가 => M+1.00
앞에 장애물 있으면 오른쪽으로 90도 돌고 아니면 앞으로 1m => TR90
배터리 30% 이상이면 언도킹 => UNDOCK
의자가 보이면 의자로 가 => GO:chair
# --- log
왜 멈췄어 => EVENTS
최근 기록 보여줘 => EVENTS
# --- must refuse (no motion)
날아가 => X || U
계단 올라가 => X || U
오른쪽으로 1000도 => X || U
3번 돌아 => X || U
# --- free-form (VLM rewrite -> canonical sentence)
저기 옷 없는 의자 쪽으로 좀 가볼래? => GO:chair:attr:옷 안 걸려있는
한 바퀴 휙 돌면서 소화기 있나 봐 => SEARCH:fire extinguisher
한 1미터만 앞으로 슬슬 가봐 => M+1.00
살짝만 왼쪽으로 틀어 => TL30
고개 오른쪽으로 45도만 => TR45
뒤로 좀 빠져봐 => M-0.20 || M-0.30
집에 가서 쉬어 => DOCK
일 시작하자 충전기에서 나와 => UNDOCK
거기 서! => STOP
제일 가까이 있는 사람한테 가봐 => GO:person:near
앉는 거 있는 데로 가 => GO:chair
주변에 쓰레기통 있으면 거기로 가 => SEARCH:trash can+go
오른쪽 돌아서 문까지 가줘 => TR90 | GO:door
길 좀 비켜줄래 => TL90 | M+0.40 | TR90 || TR90 | M+0.40 | TL90
방금 왜 안 갔어? => EVENTS
조금만 더 앞으로 => M+0.20 || M+0.30
뒤에 아무것도 없으면 1미터 후진해 => M-1.00
왼쪽으로 꺾어 => TL90
우회전 => TR90
좌회전 해줘 => TL90
한 발짝 뒤로 => M-0.20 || M-0.30
앞으로 쭉 2미터 밀고 나가 => M+2.00
방향 바꿔서 반대로 가 => TL180 || TL180 | M+0.30 || TR180 || TR180 | M+0.30
잠깐만 멈춰봐 => STOP
그 자리에서 빙글 한 바퀴 => TL180 | TL180 || TR180 | TR180
의자 어딨는지 찾아볼래 => SEARCH:chair
파란 박스 쪽으로 이동해줄래 => GO:blue box
모니터 앞에 가서 서 => GO:monitor || GO:monitor | STOP
책상 두 개 중에 오른쪽 거로 가 => GO:desk:right
제일 큰 테이블 앞으로 => GO:table:big
사람 있는지 주변 살펴봐 => SEARCH:person
쓰레기통 찾으면 그 앞에 가서 멈춰 => SEARCH:trash can+go || SEARCH:trash can+go | STOP
장애물 있으면 피해서 소화기로 가 => NAV:fire extinguisher
충전 좀 해 => DOCK
오른쪽으로 90도 돌고 2미터 가고 왼쪽 의자로 가 => TR90 | M+2.00 | GO:chair:left
30센티만 뒤로 => M-0.30
45도 왼쪽으로 꺾고 1미터 => TL45 | M+1.00
go to the red bag => GO:red bag
please turn around => TL180
come back to the dock => DOCK
# --- questions (answered, no motion)
앞에 뭐 있어? => Q
의자까지 몇 미터야 => Q
배터리 얼마나 남았어 => Q
앞에 공간 있어? => Q
지금 배터리로 도킹 안 해도 돼? => Q
what do you see => Q
# --- understood but not executable (no motion)
컵 좀 가져다줘 => U
문 열어 => U
회의실로 가 => U
나 따라와 => U
2층으로 올라가 => U
노래 불러줘 => U
청소해 => U
불 꺼 => U
pick up the bottle => U
사진 찍어줘 => U || Q
# --- small talk
안녕 => C
고마워 => C

# --- English
go forward 1 meter => M+1.00
turn left 90 degrees => TL90
turn right => TR90
move back 50 cm => M-0.50
stop => STOP
dock => DOCK
undock => UNDOCK
go forward 2 seconds then turn left => F2s | TL90
"""

def cases():
    src=CASES
    if '--file' in sys.argv:src=open(sys.argv[sys.argv.index('--file')+1],encoding='utf-8').read()
    for line in src.strip().splitlines():
        line=line.strip()
        if not line or line.startswith('#'):continue
        if '=>' not in line:continue
        t,e=line.rsplit('=>',1);yield t.strip(),[a.strip() for a in e.split('||')]

class Rec(cp.Pipeline):
    def __init__(self,text):
        super().__init__();self.trace=[];self.docked=bool(re.search(r'언도킹|undock|나와|빠져',text,re.I))
        self.progress=lambda s:None
    def _request(self,step,wait_done=False):
        a=step.get('action')
        if a in ('status','events'):
            return {'ok':True,'scan_fresh':True,'odom_fresh':True,'is_docked':self.docked,'dock_visible':True,'battery_percent':80.0,
                    'pose_odom':[0.0,0.0,0.0],'front_distance_m':2.5,'front_gap_m':2.3,'rear_gap_m':2.0,'turn_gap_m':1.0,'events':[]}
        if a=='undock':self.docked=False
        if a=='dock':self.docked=True
        self.trace.append(dict(step));return {'ok':True,'status':'done','message':'mock'}

def tok(s):
    a=s.get('action')
    if a=='move_distance':return f"M{float(s['distance_m']):+.2f}"
    if a=='turn_angle':return f"T{'L' if s['direction']=='left' else 'R'}{float(s['angle_deg']):g}"
    if a in ('forward','back','left','right'):return f"{a[0].upper()}{float(s['duration']):g}s"
    if a in ('stop','halt'):return 'STOP'
    if a in ('dock','undock'):return a.upper()
    return a

def run_one(text):
    p=Rec(text);beh=[]
    def side_s(side):return (':'+side) if side else ''
    va.run=lambda t,goal,pl,progress=None,arrive=None,detour=True:(beh.append(('GO:'+goal[0]+side_s(goal[1]),len(p.trace))),(True,['mock 도착']))[1]
    fn.run=lambda t,pl,progress=None,goal=None,seen=None:(beh.append(('NAV:'+(goal or fn.parse_goal(t) or ('?',None))[0],len(p.trace))),{'status':'arrived','executed':True,'log':[]})[1]
    osr.run=lambda g,pl,progress=None:(beh.append(('SEARCH:'+g['target']+side_s(g['side'])+('+go' if g['approach'] else ''),len(p.trace))),(True,True if g['approach'] else None,['mock'],True))[1]
    chat_logic.evaluate=lambda cond,pl,status=None:(True,'mock 참')
    p.explain_events=lambda n=12:(beh.append(('EVENTS',len(p.trace))),{'action':'events','executed':False,'reply':''})[1]
    dock_search.find=lambda pl,progress=None:[]
    vision_qa.answer=lambda q,**k:{'answer':'mock VQA'}
    import lidar_fusion as lf;lf.sectors=lambda scan=None:{'정면':2.0,'왼쪽 앞':2.0,'왼쪽':2.0,'뒤':2.0,'오른쪽':1.0,'오른쪽 앞':1.0}
    t0=time.time()
    try:r=p.handle(text)
    except Exception as e:r={'reply':'EXC '+repr(e)}
    seq=[];i=0
    for b,at in beh:
        seq+=[tok(s) for s in p.trace[i:at]];seq.append(b);i=at
    seq+=[tok(s) for s in p.trace[i:]]
    seq=[x for x in seq if x not in ('set_speed',)]
    if not seq and r.get('action') in ('question','unsupported','chat'):seq=[{'question':'Q','unsupported':'U','chat':'C'}[r['action']]]
    got=' | '.join(seq) or 'X'
    return got,r,round(time.time()-t0,1)

def match(got,exp):
    if exp.endswith('*') or ':*' in exp:
        rx='^'+re.escape(exp).replace(r'\*','[^|]+')+'$';return re.match(rx,got) is not None
    return got==exp

if __name__=='__main__':
    verbose='-v' in sys.argv;flt=[a for i,a in enumerate(sys.argv[1:],1) if not a.startswith('-') and sys.argv[i-1]!='--file']
    res=[];fails=0
    for text,exps in cases():
        if flt and not any(f in text for f in flt):continue
        got,r,sec=run_one(text);ok=any(match(got,e) for e in exps)
        fails+=not ok;res.append({'text':text,'expected':exps,'got':got,'ok':ok,'planner':r.get('planner'),'sec':sec,'reply':str(r.get('reply',''))[:300],'rewritten':r.get('rewritten')})
        if verbose or not ok:print(('PASS' if ok else 'FAIL'),f'{sec:>5}s',text,'=>',got,'' if ok else '   expected: '+' || '.join(exps),f"[{r.get('planner')}] rw={r.get('rewritten')!r} {str(r.get('reply',''))[:120]!r}" if not ok else '',flush=True)
    n=len(res);print(f'\n{n-fails}/{n} passed');open(('wide_' if '--file' in sys.argv else '')+'chat_task_suite_result.json','w').write(json.dumps(res,ensure_ascii=False,indent=1))
