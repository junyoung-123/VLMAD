"""Click-to-go on the office map (2026-11-12).
Plans an A* path on the PLY-derived obstacle grid (inflated by the robot footprint), then drives it as short
turn_angle + move_distance segments through Pipeline._request (LiDAR pre-planning + gateway safety still apply).
Re-reads the localizer pose (data/map_pose.json) after every segment. Stops on any block, stop request or lost pose."""
import json,math,time,heapq
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;DATA=HERE/'data'
SEG_MAX_M=0.7;ARRIVE_M=0.25;MAX_STEPS=90;MAX_REPLANS=15;LIVE_RANGE_M=3.0;LEG_GAP_M=0.70
# 2026-11-13: live obstacles are planned with real clearance (gateway stops at 0.10-0.15 m body gap, so a path
# hugging an obstacle at 3 cm always got blocked). Try generous first, shrink only if no route exists.
LIVE_CLEAR_M=(0.22,0.14,0.03);CHAIR_R=0.30;PLAN_LEVELS=((0.22,True),(0.14,True),(0.14,False),(0.03,False));SOFT_CLEAR_M=0.15;SOFT_COST=3.0

def pose(max_age=3.0):
    try:st=json.loads((DATA/'map_pose.json').read_text())
    except Exception:return None
    if not st.get('localized') or 'x' not in st or time.time()-float(st.get('updated_at',0))>max_age:return None
    return st

_GRID=None
def load_grid():
    global _GRID
    if _GRID is not None:return _GRID
    z=np.load(HERE/'office_map'/'office_map_loc.npz');occ=z['occ']
    if 'area' in z.files:occ=occ|~z['area']          # outside the reconstructed floor = not drivable
    if 'occ_furniture' in z.files:occ=occ|z['occ_furniture']   # PLY furniture below 0.8 m (desks the 19 cm LiDAR sees only as legs)
    _GRID=(occ,float(z['res']),z['origin']);return _GRID

def inflate(occ,cells):
    out=occ.copy();r=int(math.ceil(cells))
    for di in range(-r,r+1):
        for dj in range(-r,r+1):
            if di*di+dj*dj<=cells*cells:out|=np.roll(np.roll(occ,di,0),dj,1)
    out[:r,:]=out[-r:,:]=True;out[:,:r]=out[:,-r:]=True
    return out

def astar(block,s,g,soft=None):
    H,W=block.shape;openq=[(0,s)];came={s:None};cost={s:0.0}
    nb=[(-1,0,1),(1,0,1),(0,-1,1),(0,1,1),(-1,-1,1.414),(-1,1,1.414),(1,-1,1.414),(1,1,1.414)]
    while openq:
        _,c=heapq.heappop(openq)
        if c==g:break
        for di,dj,w in nb:
            n=(c[0]+di,c[1]+dj)
            if not(0<=n[0]<H and 0<=n[1]<W) or block[n]:continue
            nc=cost[c]+w*(SOFT_COST if soft is not None and soft[n] else 1.0)   # prefer staying away from walls/furniture
            if nc<cost.get(n,1e18):cost[n]=nc;came[n]=c;heapq.heappush(openq,(nc+math.hypot(g[0]-n[0],g[1]-n[1]),n))
    if g not in came:
        # unreachable: fall back to the explored cell closest to the goal (caller decides if close enough)
        g=min(came,key=lambda c:math.hypot(g[0]-c[0],g[1]-c[1]))
    path=[g]
    while came[path[-1]] is not None:path.append(came[path[-1]])
    return path[::-1]

def los(block,a,b):
    n=int(max(abs(b[0]-a[0]),abs(b[1]-a[1])))+1
    for t in np.linspace(0,1,n+1):
        if block[int(round(a[0]+(b[0]-a[0])*t)),int(round(a[1]+(b[1]-a[1])*t))]:return False
    return True

def live_obstacles(st,dyn=None):
    """Mark what the LiDAR sees right now (<=LIVE_RANGE_M) on the map grid, using the localizer pose."""
    occ,res,org=load_grid()
    if dyn is None:dyn=np.zeros(occ.shape,np.uint8)   # bit1 = seen obstacle (+leg joins), bit2 = assumed chair-base disk
    try:
        import lidar_fusion as lf
        pb=lf.points_base(lf.load_scan(1.0))[:,:2]
    except Exception:return dyn,0
    pb=pb[np.hypot(pb[:,0],pb[:,1])<=LIVE_RANGE_M];k=float(st.get('k',1.0));c,s_=math.cos(st['yaw']),math.sin(st['yaw'])
    if len(pb)==0:return dyn,0
    # 2026-11-12: chair/table legs show up as isolated points with robot-sized gaps between them.
    # Join points closer than LEG_GAP_M (robot cannot sensibly pass between them) so a leg group blocks as one piece.
    q=np.round(pb/0.05).astype(int);_,ui=np.unique(q[:,0]*100003+q[:,1],return_index=True);pt=pb[ui]
    segs=[];disks=None
    if len(pt)>1:
        d=np.hypot(pt[:,None,0]-pt[None,:,0],pt[:,None,1]-pt[None,:,1])
        # only isolated returns (legs) are joined; walls/panels are dense and already solid,
        # joining them made fans that closed real passages. Also only nearby (<=2 m, reliable).
        iso=((d<0.15).sum(1)<=3)&(np.hypot(pt[:,0],pt[:,1])<=2.0)
        a,b=np.nonzero(np.triu((d>0.06)&(d<LEG_GAP_M)&iso[:,None]&iso[None,:],1))
        for t in np.linspace(0,1,12):segs.append(pt[a]*(1-t)+pt[b]*t)
        # 2026-11-13: an office chair shows up at LiDAR height (~19 cm) only as its thin centre post / a leg, while its
        # 5-spoke wheel base (below the LiDAR) reaches ~0.33 m around it. Treat every small isolated return as a
        # chair-base disk so the path keeps the bumper clear of the invisible spokes.
        small=((d<0.30).sum(1)<=6)&(np.hypot(pt[:,0],pt[:,1])<=2.5)
        if small.any():
            ang=np.linspace(0,2*np.pi,24,endpoint=False);ring=[]
            for rr in (0.12,0.22,CHAIR_R):ring.append(np.stack([rr*np.cos(ang),rr*np.sin(ang)],1))
            ring=np.vstack(ring)
            disks=(pt[small][:,None,:]+ring[None,:,:]).reshape(-1,2)
    new=0
    for pts,bit in ((np.vstack([pb]+segs) if segs else pb,1),(disks,2)):
        if pts is None or len(pts)==0:continue
        mx=st['x']+k*(c*pts[:,0]-s_*pts[:,1]);my=st['y']+k*(s_*pts[:,0]+c*pts[:,1])
        i=np.round((my-org[1])/res).astype(int);j=np.round((mx-org[0])/res).astype(int)
        m=(i>=0)&(i<occ.shape[0])&(j>=0)&(j<occ.shape[1])
        if bit==1:new=int((dyn[i[m],j[m]]&1==0).sum())
        dyn[i[m],j[m]]|=bit
    return dyn,new

def segment_blocked(st,target,dyn):
    """True if the straight leg robot->target crosses an obstacle under the SAME grid the planner uses."""
    block,s0,res,org=blocking((st['x'],st['y']),float(st.get('k',1.0)),dyn,0.03,False)   # = weakest plan level
    t=(int(round((target[1]-org[1])/res)),int(round((target[0]-org[0])/res)))
    H,W=block.shape
    if not(0<=t[0]<H and 0<=t[1]<W):return True
    return not los(block,s0,t)

_STATIC={}
def blocking(start_xy,k,extra=None,live_clear=0.03,disks=True):
    """Inflated obstacle grid shared by plan() and segment_blocked() (same rule => no plan/check disagreement).
    Static map: footprint + 3 cm (narrow passages stay open). Live LiDAR obstacles: footprint + live_clear."""
    occ,res,org=load_grid();cells=(0.171+0.03)*k/res
    key=round(k,3)
    if key not in _STATIC:_STATIC[key]=inflate(occ,cells)
    block=_STATIC[key].copy()
    s=(int(round((start_xy[1]-org[1])/res)),int(round((start_xy[0]-org[0])/res)));r=int(cells)
    if extra is not None and extra.dtype!=bool:extra=(extra&(3 if disks else 1))>0
    if extra is not None and extra.any():
        lc=(0.171+live_clear)*k/res;live=inflate(extra,lc);R=int(lc)
        # the robot may already be closer than live_clear to something: let it leave that zone (raw obstacle cells stay)
        live[max(0,s[0]-R):s[0]+R+1,max(0,s[1]-R):s[1]+R+1]=False
        block|=live|inflate(extra,cells)
    block[max(0,s[0]-r):s[0]+r+1,max(0,s[1]-r):s[1]+r+1]=False   # robot's own footprint
    return block,s,res,org

def soft_grid(k):
    occ,res,org=load_grid();key=('soft',round(k,3))
    if key not in _STATIC:_STATIC[key]=inflate(occ,(0.171+SOFT_CLEAR_M)*k/res)
    return _STATIC[key]

def plan(start_xy,goal_xy,k=1.0,extra=None):
    """Try the widest live-obstacle clearance that still reaches the goal."""
    last=None
    # 2026-11-13: chair-base disks first; in tight spots (people's legs, chair rows) they can seal a real passage,
    # so fall back to the plain LiDAR returns before giving up.
    for clr,dk in PLAN_LEVELS:
        xy,err=_plan(start_xy,goal_xy,k,extra,clr,dk)
        if not err:return xy,None
        last=last or err
    return None,last

def _plan(start_xy,goal_xy,k,extra,live_clear,disks=True):
    occ,res,org=load_grid()
    block,s,res,org=blocking(start_xy,k,extra,live_clear,disks)
    def cell(x,y):return (int(round((y-org[1])/res)),int(round((x-org[0])/res)))
    g=cell(*goal_xy);H,W=occ.shape
    if not(0<=g[0]<H and 0<=g[1]<W):return None,'목표가 지도 밖입니다.'
    if block[g]:
        free=np.argwhere(~block);d=np.hypot(free[:,0]-g[0],free[:,1]-g[1]);i=int(np.argmin(d))
        if d[i]*res>0.6:return None,'목표 지점이 가구/장애물 위라 갈 수 없습니다.'
        g=tuple(free[i])
    soft=soft_grid(k)&~block
    path=astar(block,s,g,soft)
    if path is None:return None,'지도상 경로가 없습니다.'
    miss=math.hypot(path[-1][0]-g[0],path[-1][1]-g[1])*res/k
    if miss>0.8:return None,f'그 위치까지 이어진 통로가 지도에 없습니다 (가장 가까이 갈 수 있는 곳이 {miss:.1f} m 떨어짐).'
    # string-pull to waypoints
    wps=[path[0]];i=0
    while i<len(path)-1:
        j=len(path)-1
        while j>i+1 and not los(block,path[i],path[j]):j-=1
        wps.append(path[j]);i=j
    xy=[(org[0]+c[1]*res,org[1]+c[0]*res) for c in wps[1:]]
    return xy,None

def ensure_undocked(pipeline,progress=lambda m:None):
    """2026-11-12: autonomous mode starting on the dock -> undock first (gateway undock action, its own safety checks).
    Returns (ok, message)."""
    st=pipeline._request({'action':'status'},False)
    if not st.get('ok'):return False,'로봇 상태를 읽지 못했습니다.'
    if not st.get('is_docked'):return True,''
    msg=''
    for attempt in (1,2):
        progress('도크에 결합돼 있어 먼저 언도킹합니다 …' if attempt==1 else '언도킹 다시 시도 …')
        r=pipeline._request({'action':'undock'},True)
        if r.get('ok') and r.get('status')=='done':time.sleep(2.0);return True,'언도킹 완료'
        msg=str(r.get('message',r.get('status','')))
        if '조이스틱' in msg:break
        # 2026-11-13: the gateway gives up when one LiDAR scan arrives late during undock ("센서 통신 중단"),
        # but the Create3 undock often finishes anyway -> check the real dock state before calling it a failure.
        time.sleep(4.0)
        st=pipeline._request({'action':'status'},False)
        if st.get('ok') and not st.get('is_docked'):return True,'언도킹 완료 (센서 지연 경고 후 도크 분리 확인)'
    return False,'언도킹 실패: '+msg

def run(goal_xy,pipeline,progress=lambda m:None,final_yaw=None):
    """logs every map goal + outcome to data/map_goto_log.jsonl (debugging)."""
    st0=pose();t0=time.time()
    try:ok,log=_run(goal_xy,pipeline,progress,final_yaw)
    except Exception as e:ok,log=False,['오류: '+str(e)]
    try:
        with open(DATA/'map_goto_log.jsonl','a') as f:f.write(json.dumps({'time':t0,'goal':list(goal_xy),'start':st0,'ok':ok,'log':log,'secs':round(time.time()-t0,1)},ensure_ascii=False)+'\n')
    except Exception:pass
    return ok,log

def _run(goal_xy,pipeline,progress=lambda m:None,final_yaw=None):
    gen=getattr(pipeline,'cancel_generation',0);log=[]
    def stopped():return getattr(pipeline,'cancel_generation',0)!=gen
    st=pose()
    if st is None:
        # 2026-11-12: uncertain pose -> rotate in place to find it, then go
        ok,l=localize_by_rotation(pipeline,progress)
        log+=l;st=pose()
        if not ok or st is None:return False,log+['지도 위 로봇 위치가 확정되지 않아 이동하지 않았습니다.']
    if st.get('docked'):
        ok,msg=ensure_undocked(pipeline,progress)
        if not ok:return False,[msg+' → 지도 이동을 시작하지 않았습니다.']
        log.append(msg)
        for _ in range(20):                       # wait for the localizer to see the undocked pose
            time.sleep(0.5);st=pose()
            if st is not None and not st.get('docked'):break
        if st is None:return False,log+['언도킹 후 지도 위치를 잃었습니다. 지도를 끌어서 위치를 지정하세요.']
    k=float(st.get('k',1.0))
    snaps=[]                                   # last few live LiDAR snapshots (people/chairs that moved away fade out)
    mem=[None]                                 # 2026-11-13: what blocked us stays remembered for this run (no re-trying the same spot)
    def look(st):
        g,_=live_obstacles(st);snaps.append(g);del snaps[:-3]
        out=snaps[0].copy() if mem[0] is None else snaps[0]|mem[0]
        for g2 in snaps[1:]:out|=g2
        return out
    dyn=look(st)
    wps,err=plan((st['x'],st['y']),goal_xy,k,dyn)
    if err:return False,['이동하지 않았습니다: '+err+' (현재 LiDAR 장애물 반영)']
    def plen(st,w):return sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip([(st['x'],st['y'])]+w[:-1],w))/k
    log.append(f'경로 계획: 경유점 {len(wps)}개, 약 {plen(st,wps):.1f} m');progress(log[-1])
    if getattr(pipeline,'on_path',None):pipeline.on_path(wps)
    wi=0;replans=0;history=[];drifts=0
    def face(target_yaw,yaw,log):
        if target_yaw is None:return True,log
        turn=math.degrees((target_yaw-yaw+math.pi)%(2*math.pi)-math.pi)
        if abs(turn)>5:
            progress(f'최종 방향 맞추기: {"왼쪽" if turn>0 else "오른쪽"} {abs(turn):.0f}°')
            r=pipeline._request({'action':'turn_angle','direction':'left' if turn>0 else 'right','angle_deg':round(abs(turn),1),'speed':'slow'},True)
            if not r.get('ok') or r.get('status')!='done':log.append('최종 방향 회전 실패: '+str(r.get('message','')));return False,log
            log.append(f'최종 방향 {abs(turn):.0f}° 회전');time.sleep(1.0)
        return True,log
    def back_off(m=0.25):
        ok,how=escape_for_turn(pipeline,progress,m)
        if ok:log.append('회피: '+how)
        return ok
    def avoid(why,turn_blocked=False):
        """2026-11-12: obstacle on the path -> wait briefly (people move), re-scan, re-plan around it;
        if boxed in, back off and try again. Gives up only when no route exists or no progress is made."""
        nonlocal wps,wi,replans,dyn
        replans+=1
        if why.startswith('앞이 막힘') or why.startswith('회전 공간'):
            st0=pose()
            if st0 is not None:
                g0,_=live_obstacles(st0)
                mem[0]=g0 if mem[0] is None else (mem[0]|g0)
        if replans>MAX_REPLANS:return f'{MAX_REPLANS}번 회피를 시도했지만 계속 막혔습니다.'
        progress(f'↻ 회피 {replans}: {why} → 잠시 대기 후 다시 확인');time.sleep(1.5)
        if stopped():return '정지 요청'
        if turn_blocked and not back_off():return '옆이 너무 가까워 제자리 회전을 못 하고, 앞뒤로 빠져나갈 공간도 없습니다. 로봇을 조금 옮겨 주세요.'
        for attempt in (0,1):
            st=pose()
            if st is None:return '위치 추정이 끊겼습니다.'
            history.append((st['x'],st['y']))
            stuck=len(history)>=4 and max(math.hypot(px-st['x'],py-st['y']) for px,py in history[-4:])/k<0.10
            if stuck and not getattr(avoid,'backed',False):
                avoid.backed=True;history.clear()
                if back_off(0.30):continue
            elif stuck:
                return '제자리에서 우회를 반복해 중단했습니다 (주변이 막혀 있음).'
            dyn=look(st)
            w,err=plan((st['x'],st['y']),goal_xy,k,dyn)
            if not err:
                wps,wi=w,0
                log.append(f'↻ 회피 {replans}: {why} → 새 경로 경유점 {len(wps)}개, 약 {plen(st,wps):.1f} m');progress(log[-1])
                if getattr(pipeline,'on_path',None):pipeline.on_path(wps)
                return None
            if attempt==0 and not back_off():break
        return err+' (장애물 반영 후 우회 경로 없음)'
    for step in range(MAX_STEPS):
        if stopped():log.append('정지 요청으로 중단');return False,log
        st=pose()
        if st is None:log.append('위치 추정이 끊겨 중단했습니다.');return False,log
        x,y,yaw=st['x'],st['y'],st['yaw'];gx,gy=goal_xy
        if math.hypot(gx-x,gy-y)/k<=ARRIVE_M:
            log.append(f'도착 (목표까지 {math.hypot(gx-x,gy-y)/k:.2f} m)')
            return face(final_yaw,yaw,log)
        while wi<len(wps)-1 and math.hypot(wps[wi][0]-x,wps[wi][1]-y)/k<0.20:wi+=1
        dyn=look(st)
        if segment_blocked(st,wps[wi],dyn):
            err=avoid('다음 구간에 장애물')
            if err:log.append('중단: '+err);return False,log
            continue
        tx,ty=wps[wi];d=math.hypot(tx-x,ty-y)/k
        turn=math.degrees((math.atan2(ty-y,tx-x)-yaw+math.pi)%(2*math.pi)-math.pi)
        if abs(turn)>8:
            progress(f'[{step+1}] {"왼쪽" if turn>0 else "오른쪽"} {abs(turn):.0f}° 회전 (경유점 {wi+1}/{len(wps)})')
            r=pipeline._request({'action':'turn_angle','direction':'left' if turn>0 else 'right','angle_deg':round(abs(turn),1),'speed':'slow'},True)
            if not r.get('ok') or r.get('status')!='done':
                if stopped():log.append('정지 요청으로 중단');return False,log
                err=avoid('회전 공간 부족 ('+str(r.get('message',''))[:40]+')',turn_blocked=True)
                if err:log.append('중단: '+err);return False,log
                continue
            time.sleep(1.2);continue
        seg=round(min(SEG_MAX_M,d),2)
        if seg<0.10:
            # gateway minimum segment is 0.10 m: skip tiny legs; if it is the final leg and we are close enough, finish
            if wi<len(wps)-1:wi+=1;continue
            if math.hypot(gx-x,gy-y)/k<=ARRIVE_M+0.10:
                log.append(f'도착 (목표까지 {math.hypot(gx-x,gy-y)/k:.2f} m)')
                return face(final_yaw,yaw,log)
            # 2026-11-13: last waypoint reached but the goal itself is blocked (planner snapped it to the nearest free
            # cell, e.g. a chair stands on the tapped spot): stop here instead of nudging 0.10 m back and forth.
            log.append(f'목표 근처 도착 (목표 지점은 장애물로 막혀 {math.hypot(gx-x,gy-y)/k:.2f} m 앞에서 멈춤)')
            return face(final_yaw,yaw,log)
        progress(f'[{step+1}] 전진 {seg:.2f} m (경유점 {wi+1}/{len(wps)}, 목표까지 {math.hypot(gx-x,gy-y)/k:.1f} m)')
        final_leg=(wi>=len(wps)-1)
        # mid-route legs pass through narrow gaps: skip the "keep turning room at the end" rule there
        # (straight-corridor and stop-gap checks still apply); keep it for the final leg.
        r=pipeline._request({'action':'move_distance','distance_m':seg,'speed':'slow','_no_turn_room':not final_leg},True)
        msg=str(r.get('message',''))
        if stopped():log.append('정지 요청으로 중단');return False,log
        if 'heading drift' in msg:
            # 2026-11-13: the heading jumps when the bumper hits something BELOW the LiDAR plane (office-chair
            # spokes/wheels) or when a floor groove twists the robot. Assume a low obstacle right in front: remember
            # it as a droppable 'disk' (bit 2: planner first avoids it, but can still cross if that is the only way,
            # e.g. a real groove), back off a little and re-plan around it.
            drifts+=1
            if drifts>6:log.append('방향이 계속 틀어져 중단했습니다 (낮은 장애물 또는 바닥 요철).');return False,log
            st1=pose()
            if st1 is not None:
                occ,res,org=load_grid();k1=float(st1.get('k',1.0));c1,s1=math.cos(st1['yaw']),math.sin(st1['yaw'])
                ang=np.linspace(0,2*np.pi,24,endpoint=False);pts=[(0.0,0.0)]+[(r*math.cos(a),r*math.sin(a)) for r in (0.10,0.20) for a in ang]
                g=np.zeros(occ.shape,np.uint8)
                for px,py in pts:
                    bx,by=0.171+0.15+px,py
                    mx=st1['x']+k1*(c1*bx-s1*by);my=st1['y']+k1*(s1*bx+c1*by)
                    i=int(round((my-org[1])/res));j=int(round((mx-org[0])/res))
                    if 0<=i<occ.shape[0] and 0<=j<occ.shape[1]:g[i,j]=2
                mem[0]=g if mem[0] is None else (mem[0]|g)
            log.append('방향 틀어짐 → 앞에 낮은 장애물(의자 다리 등) 접촉 추정, 뒤로 빠져 우회');progress(log[-1])
            # back straight out only (never the forward half of escape_for_turn: that would push into the obstacle)
            pipeline._request({'action':'move_distance','distance_m':-0.15,'speed':'slow','_no_turn_room':True},True);time.sleep(0.8)
            if stopped():log.append('정지 요청으로 중단');return False,log
            err=avoid('낮은 장애물 추정')
            if err:log.append('중단: '+err);return False,log
            continue
        if 'distance must be' in msg:   # gateway segment-length rule, not an obstacle
            log.append('구간 길이 오류로 중단: '+msg);return False,log
        if (r.get('preplanned') and (not r.get('ok') or 'm만 이동' in msg)) or not r.get('ok') or r.get('status')!='done':
            if not r.get('preplanned') and not ('LiDAR' in msg or 'blocked' in str(r.get('status','')) or '장애물' in msg):
                log.append('전진 중단: '+msg);return False,log
            time.sleep(0.5)
            err=avoid('앞이 막힘 ('+msg.split(' / ')[0][:50]+')')
            if err:log.append('중단: '+err);return False,log
            continue
        time.sleep(1.0)
    log.append(f'{MAX_STEPS}단계 안전 상한 도달');return False,log


PRE_DOCK_M=0.70
def dock_go(pipeline,progress=lambda m:None):
    """2026-11-12 AD 도킹 button: drive on the map to 0.7 m in front of the registered dock, face it, then run
    the normal docking command (camera dock search if the IR dock is not visible + Create3 dock action)."""
    st=pipeline._request({'action':'status'},False)
    if st.get('is_docked'):return True,['이미 도크에 결합돼 있습니다.']
    try:d=json.loads((HERE/'office_map'/'dock_pose.json').read_text())
    except Exception:return False,['도크 위치가 등록돼 있지 않습니다.']
    p=pose()
    if p is None:
        ok,l=localize_by_rotation(pipeline,progress);p=pose()
        if not ok or p is None:return False,l+['지도 위 로봇 위치가 확정되지 않아 도킹하지 않았습니다.']
    k=float(p.get('k',1.0))
    pre=(d['x']-PRE_DOCK_M*k*math.cos(d['yaw']),d['y']-PRE_DOCK_M*k*math.sin(d['yaw']))
    log=[]
    if math.hypot(pre[0]-p['x'],pre[1]-p['y'])/k>0.30:
        progress('도크 앞 0.7 m 지점으로 이동 …')
        ok,l=run(pre,pipeline,progress,final_yaw=d['yaw']);log+=l
        if not ok:return False,log+['도크 앞까지 가지 못해 도킹하지 않았습니다.']
    else:
        ok,l=_face_only(pipeline,p,d['yaw'],progress);log+=l
        if not ok:return False,log
    progress('도킹 시작 …')
    r=pipeline.handle('도킹')
    log.append(str(r.get('reply','')))
    st=pipeline._request({'action':'status'},False)
    return bool(st.get('is_docked')),log+(['도킹 완료'] if st.get('is_docked') else ['도킹이 확인되지 않았습니다.'])

def _face_only(pipeline,p,target_yaw,progress):
    turn=math.degrees((target_yaw-p['yaw']+math.pi)%(2*math.pi)-math.pi)
    if abs(turn)<=5:return True,[]
    progress(f'도크 방향으로 {abs(turn):.0f}° 회전')
    r=pipeline._request({'action':'turn_angle','direction':'left' if turn>0 else 'right','angle_deg':round(abs(turn),1),'speed':'slow'},True)
    return (r.get('ok') and r.get('status')=='done'),[f'도크 방향 회전 {abs(turn):.0f}°']

def escape_for_turn(pipeline,progress=lambda m:None,m=0.25):
    """2026-11-12: something sits too close beside the robot for an in-place turn. Move straight out of it:
    back first, then forward. The turn-room rule is skipped for this move (it is the way OUT of the tight spot);
    the stop gap ahead/behind is still enforced by pre-planning and the gateway."""
    for d,name in ((-m,'뒤로'),(m,'앞으로')):
        progress(f'회전 공간 확보: {name} {m:.2f} m')
        r=pipeline._request({'action':'move_distance','distance_m':d,'speed':'slow','_no_turn_room':True},True)
        if r.get('ok') and r.get('status')=='done':
            time.sleep(1.0);return True,f'{name} {m:.2f} m 이동해서 회전 공간 확보'
    return False,''

def localize_by_rotation(pipeline,progress=lambda m:None,step_deg=45,max_steps=8,fresh=True):
    """2026-11-12: pose uncertain -> turn in place in 45° steps (LiDAR-gated turn_angle) so the localizer sees
    the room from several headings; stop as soon as the pose is confirmed. Only on user request (button/map tap)."""
    if fresh:
        (DATA/'map_relocalize.json').write_text(json.dumps({'requested_at':time.time(),'by':'rotation'}))
        time.sleep(3.0)
    st=pose()
    if st is not None:return True,['현재 위치에서 바로 확정']
    gen=getattr(pipeline,'cancel_generation',0)
    s0=pipeline._request({'action':'status'},False)
    if s0.get('is_docked'):return False,['도크에 결합돼 있어 회전하지 않았습니다 (도크 기준 위치를 기다리세요).']
    log=[]
    for i in range(max_steps):
        if getattr(pipeline,'cancel_generation',0)!=gen:return False,log+['정지 요청으로 중단']
        progress(f'위치 찾는 중: 제자리 회전 {i+1}/{max_steps} ({step_deg}°)')
        r=pipeline._request({'action':'turn_angle','direction':'left','angle_deg':float(step_deg),'speed':'slow'},True)
        if not r.get('ok') or r.get('status')!='done':
            ok,how=escape_for_turn(pipeline,progress)
            if ok:
                log.append(how)
                r=pipeline._request({'action':'turn_angle','direction':'left','angle_deg':float(step_deg),'speed':'slow'},True)
            if not r.get('ok') or r.get('status')!='done':
                return False,log+['옆이 너무 가까워 회전하지 못했습니다 · 로봇을 조금 옮기거나 지도를 끌어서 위치를 지정하세요.']
        for _ in range(8):                       # give the localizer a few cycles (search runs every ~3 s)
            time.sleep(0.6)
            if pose() is not None:return True,log+[f'{(i+1)*step_deg}° 회전 후 위치 확정']
        log.append(f'{(i+1)*step_deg}° 회전: 아직 불확실')
    return False,log+['한 바퀴 돌아도 위치가 확정되지 않았습니다. 지도를 끌어서 위치를 지정하세요.']
