"""Object-goal navigation without VFM: camera VLM bbox + LiDAR range -> odom goal -> Nav2 path (2026-11-10).

  "의자로 가", "사람 피해서 문으로 가", "왼쪽 의자까지 자율주행"
1. Qwen3-VL grounding (with presence check) finds the target in the RGB frame.
2. LiDAR points projected into that bbox give the true range/bearing (lidar_fusion).
3. Gateway status gives the odom pose -> goal = object point minus a standoff, in odom.
4. The robot's Nav2 planner_server (NavFn on a LiDAR costmap, read-only) plans a collision-free path;
   semantic_navigation.next_step turns it into <=0.2 m / <=45 deg gateway segments (LiDAR-gated, odometry closed loop).
5. Every few segments the target is re-observed (if in view) and the goal refined.
"""
import math,re,time
from semantic_navigation import compute_path,next_step,Blocked

STANDOFF_M=0.40       # goal = object point minus this (body edge ends ~0.23 m from the object)
MAX_STEPS=40
MAX_SECONDS=180
REOBSERVE_EVERY=4

class Arrived(Exception):pass

def parse_goal(text):
    """Return (english_target, side) for an object destination, or None."""
    from visual_approach import parse_visual_goal,OBJECTS,_translate
    t=str(text)
    # "X 피해서 Y로 가": destination is the noun after the avoidance clause
    m=re.search(r'피해(?:서|가지고|가며)?\s*(.+)$',t)
    if m:t=m.group(1)
    g=parse_visual_goal(t)
    if g:return g
    m=re.search(r'([가-힣A-Za-z]{1,12})\s*(?:으로|로|까지|앞으로|쪽으로)\s*(?:자율\s*)?(?:주행|가|이동|접근)',t)
    if m and m.group(1).rstrip('으') not in ('앞','뒤','왼쪽','오른쪽','위','아래','여기','거기','저기','앞쪽','뒤쪽','옆','이쪽','저쪽','그쪽'):
        from visual_approach import selector
        noun=m.group(1);side=selector(t)
        return (OBJECTS.get(noun.lower()) or (noun.lower() if re.fullmatch(r'[A-Za-z]+',noun) else _translate(noun))),side
    return None

def _goal_from(seen,pose):
    d=seen.get('distance_m')
    if d is None:raise Blocked('물체 거리를 잴 수 없습니다 (LiDAR 평면 밖이고 바닥 접점도 보이지 않음).')
    if d<=STANDOFF_M+0.08:raise Arrived(f'이미 목표 근처입니다 (물체까지 {d:.2f}m).')
    if d>5.0:raise Blocked(f'물체 거리 {d:.2f}m: 5m 이내만 자율주행합니다.')
    b=math.radians(seen['bearing_deg']);reach=max(0.0,d-STANDOFF_M)
    gx,gy=reach*math.cos(b),reach*math.sin(b)            # base_link
    x,y,yaw=pose
    return {'x':x+gx*math.cos(yaw)-gy*math.sin(yaw),'y':y+gx*math.sin(yaw)+gy*math.cos(yaw),'frame':'odom'},d

def run(text,pipeline,progress=lambda s:None,goal=None,seen=None):
    from visual_approach import locate
    target,side=goal or parse_goal(text) or (None,None)
    if not target:return {'status':'blocked','reason':'목적지 물체를 찾지 못했습니다. 예: "의자로 가"','executed':False}
    token=getattr(pipeline,'cancel_generation',0);started=time.monotonic();executed=0;log=[]
    def status():
        s=pipeline._request({'action':'status'},False)
        if not s.get('ok') or not s.get('scan_fresh') or not s.get('odom_fresh') or s.get('output_conflict') or s.get('manual_button'):
            raise Blocked('로봇 연결·센서·수동 우선 조건을 만족하지 않습니다.')
        if s.get('is_docked'):raise Blocked('충전 도크에 결합돼 있습니다. 먼저 언도킹하세요.')
        if not s.get('pose_odom'):raise Blocked('오도메트리 위치를 받지 못했습니다 (게이트웨이 업데이트 필요).')
        return s
    try:
        s=status()
        if seen is None:
            progress(f'카메라로 {target} 찾는 중 …');seen=locate(target,side)
        if seen is None:raise Blocked(f'카메라에서 {target}을(를) 찾지 못했습니다.')
        goal_xy,d=_goal_from(seen,status()['pose_odom'])
        log.append(f'{target} 인식 bbox {seen["box"]}, {"LiDAR" if seen.get("distance_source")=="lidar" else "카메라 바닥접점"} {d:.2f}m, 방향 {seen["bearing_deg"]:+.0f}° → odom 목표 ({goal_xy["x"]:.2f},{goal_xy["y"]:.2f})')
        progress(log[-1])
        last_obs=0;backed=False
        def back_off(why):
            # Nav2 cannot start inside the inflated obstacle: reverse 0.25 m first (gateway checks the rear).
            st=status()
            if (st.get('rear_gap_m') or 0)<0.40:raise Blocked(why+' — 뒤쪽도 막혀 있어 빠져나올 수 없습니다.')
            log.append(why+' → 먼저 0.25m 후진');progress(log[-1])
            r=pipeline._request({'action':'move_distance','distance_m':-0.25,'speed':'slow'},True)
            if not r.get('ok') or r.get('status')!='done':raise Blocked('후진 실패: '+str(r.get('message','')))
        st=status()
        if (st.get('front_gap_m') or 12)<0.15 or (st.get('turn_gap_m') or 12)<0.08:
            back_off(f'장애물에 너무 가까움 (앞 {st.get("front_gap_m")}m, 회전 여유 {st.get("turn_gap_m")}m)');backed=True;executed+=1
        for _ in range(MAX_STEPS):
            if time.monotonic()-started>MAX_SECONDS:raise Blocked('자율주행 제한시간 초과')
            if getattr(pipeline,'cancel_generation',0)!=token:raise Blocked('사용자가 취소했습니다.')
            status()
            try:route=compute_path(goal_xy)
            except Blocked as e:
                if backed or 'collision-free' not in str(e):raise
                back_off('Nav2: 현재 위치에서 경로 없음');backed=True;executed+=1;continue
            step=next_step(route,goal_xy)
            if step is None:
                log.append('Nav2 목표 도착 (허용오차 0.15m)');return {'status':'arrived','executed':bool(executed),'log':log}
            if getattr(pipeline,'cancel_generation',0)!=token:raise Blocked('사용자가 취소했습니다.')
            res=pipeline._request(step,True)
            if not res.get('ok') or res.get('status')!='done':raise Blocked(str(res.get('message','구간 실행 실패')))
            executed+=1
            desc=f'{step["direction"]} {step["angle_deg"]:.0f}°' if step['action']=='auto_survey' else f'전진 {step["distance_m"]:.2f}m'
            progress(f'Nav2 경로 구간 {executed}: {desc}')
            if executed-last_obs>=REOBSERVE_EVERY:
                last_obs=executed
                try:
                    again=locate(target,side,after=time.time()-0.1)
                    if again and again.get('distance_m') is not None:
                        g2,d2=_goal_from(again,status()['pose_odom'])
                        if math.hypot(g2['x']-goal_xy['x'],g2['y']-goal_xy['y'])<0.8:
                            goal_xy=g2;log.append(f'재관측: {target} LiDAR {d2:.2f}m, 목표 보정')
                except Blocked:pass
        raise Blocked('구간 수 제한 도달')
    except Arrived as e:
        log.append(str(e));return {'status':'arrived','executed':bool(executed),'log':log}
    except Exception as e:
        if executed:pipeline._request({'action':'stop'},False)
        log.append('중단: '+str(e))
        return {'status':'blocked','reason':str(e),'executed':bool(executed),'log':log}
