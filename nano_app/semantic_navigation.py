"""Semantic target -> calibrated odom goal -> Nav2 path -> bounded gateway steps.

No model-generated velocities. Every step is re-observed and replanned.
"""
import json,math,re,shlex,subprocess,time
from pathlib import Path
import numpy as np
from robot_endpoint import current_robot
DATA=Path(__file__).resolve().parent/'data'
ALIASES={'의자':'chair','chair':'chair','티비':'tv','tv':'tv','텔레비전':'tv',
         '책상':'table','테이블':'table','table':'table','박스':'box','box':'box'}
CLASSES={'chair':{'chair'},'tv':{'tv','television','monitor','computer monitor'},
         'table':{'table','desk'},'box':{'box','carton'}}

class Blocked(ValueError):pass

def parse_target(text):
    low=str(text).strip().lower()
    # Choose the destination noun, never an object in an avoidance clause.
    matches=re.findall(r'(의자|티비|텔레비전|tv|책상|테이블|박스)\s*(?:으로|로|쪽으로|까지)\s*(?:가|이동|접근)',low)
    matches+=re.findall(r'(?:go\s+to|approach)\s+(?:the\s+)?(chair|tv|table|box)\b',low)
    targets={ALIASES[m] for m in matches}
    if len(targets)!=1:raise Blocked('목적지를 하나 지정하세요. 예: 사람 피해 의자로 가')
    return targets.pop()

def target_goal(packet,target,now=None):
    now=time.time() if now is None else now
    if not bool(packet.get('calibration_verified',False)):
        raise Blocked('OAK 카메라와 VFM 좌표 보정이 검증되지 않아 목적지 이동을 차단했습니다.')
    required={'source_stamp','semantic','class_names','empty_index','pc_range','voxel_size',
              'T_odom_grid','base_position_odom','frame'}
    if not required<=packet.keys():raise Blocked('촬영 시점의 odom 변환 또는 격자 메타데이터가 없습니다.')
    age=now-float(packet['source_stamp'])
    if not 0<=age<=1.0:raise Blocked('자율주행용 관측이 1초보다 오래됐습니다. 재관측이 필요합니다.')
    T=np.asarray(packet['T_odom_grid'],float)
    if T.shape!=(4,4) or not np.isfinite(T).all() or not np.allclose(T[3],[0,0,0,1]):raise Blocked('잘못된 좌표 변환')
    if not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=1e-4) or not np.isclose(np.linalg.det(T[:3,:3]),1,atol=1e-4):raise Blocked('좌표 변환 회전이 유효하지 않습니다.')
    grid=np.asarray(packet['semantic']);names=[str(n).strip().lower() for n in packet['class_names']]
    if grid.ndim!=3:raise Blocked('잘못된 점유 격자')
    ids=[i for i,n in enumerate(names) if n in CLASSES[target] and i!=int(packet['empty_index']) and i!=255]
    indices=np.argwhere(np.isin(grid,ids))
    if len(indices)<8:raise Blocked('목적지 물체를 충분히 관측하지 못했습니다.')
    # Multiple disjoint instances must not be averaged into an invented target.
    if len(indices)>50000:raise Blocked('목적지 영역이 너무 커서 물체를 확정할 수 없습니다.')
    remaining={tuple(map(int,row)) for row in indices}
    components=[]
    while remaining:
        seed=remaining.pop();stack=[seed];component=[seed]
        while stack:
            item=stack.pop()
            for axis in range(3):
                for sign in (-1,1):
                    neighbor=list(item);neighbor[axis]+=sign;neighbor=tuple(neighbor)
                    if neighbor in remaining:
                        remaining.remove(neighbor);stack.append(neighbor);component.append(neighbor)
        if len(component)>=8:components.append(component)
        if len(components)>1:raise Blocked('목적지 물체가 여러 개여서 하나를 확정할 수 없습니다.')
    if len(components)!=1:raise Blocked('목적지 영역이 분리돼 있습니다.')
    indices=np.asarray(components[0])
    origin=np.asarray(packet['pc_range'],float)
    scale=np.broadcast_to(np.asarray(packet['voxel_size'],float),(3,))
    if origin.shape!=(6,) or not np.isfinite(origin).all() or not np.isfinite(scale).all() or np.any(scale<=0):raise Blocked('격자 크기가 유효하지 않습니다.')
    point=origin[:3]+(np.median(indices,axis=0)+.5)*scale
    xyz=(T@np.r_[point,1])[:3]
    base=np.asarray(packet['base_position_odom'],float)
    if base.shape!=(3,) or not np.isfinite(base).all():raise Blocked('촬영 시점 로봇 위치가 유효하지 않습니다.')
    delta=xyz[:2]-base[:2];distance=float(np.linalg.norm(delta))
    if not .9<distance<=4:raise Blocked('목적지가 너무 가깝거나 4m 관측 범위 밖입니다.')
    goal=xyz[:2]-delta/distance*.9
    return {'x':float(goal[0]),'y':float(goal[1]),'frame':'odom'}

def load_goal(text,data=DATA):
    target=parse_target(text)
    with np.load(Path(data)/'semantic_occ_latest.npz',allow_pickle=False) as z:
        packet={k:z[k] for k in z.files}
    return target_goal(packet,target),int(packet['frame'])

def compute_path(goal):
    host,_=current_robot()
    command='source /opt/ros/jazzy/setup.bash; source /etc/turtlebot4/setup.bash; python3 /home/ubuntu/semantic_navigation_20261023/plan_goal.py '+shlex.quote(json.dumps(goal))
    result=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=3','-o','StrictHostKeyChecking=yes','ubuntu@'+host,command],capture_output=True,text=True,timeout=22)
    rows=[r[len('PATH_RESULT='):] for r in result.stdout.splitlines() if r.startswith('PATH_RESULT=')]
    if result.returncode or not rows:raise Blocked('Nav2 경로 계산기에 연결하지 못했습니다.')
    route=json.loads(rows[-1])
    if not route.get('ok'):raise Blocked(str(route.get('reason','안전한 경로 없음')))
    return route

def next_step(route,goal):
    if route.get('frame')!='odom' or not 0<=time.time()-float(route['planned_at'])<=2:raise Blocked('경로가 오래됐거나 좌표계가 다릅니다.')
    robot=np.asarray(route['robot'],float);path=np.asarray(route['path'],float)
    if robot.shape!=(3,) or path.ndim!=2 or path.shape[1]!=2 or not np.isfinite(robot).all() or not np.isfinite(path).all():raise Blocked('잘못된 경로')
    if math.hypot(goal['x']-robot[0],goal['y']-robot[1])<=.15:return None
    if len(path)<2 or np.linalg.norm(path[0]-robot[:2])>.3:raise Blocked('경로 시작점이 현재 로봇 위치와 다릅니다.')
    lengths=np.linalg.norm(np.diff(path,axis=0),axis=1)
    if np.any(lengths>.2):raise Blocked('경로가 불연속입니다.')
    cumulative=np.r_[0,np.cumsum(lengths)]
    # 2026-11-10: longest straight chord (<=0.5 m) that stays within 3 cm of the planned path.
    def chord(i):
        delta=path[i]-robot[:2];distance=float(np.linalg.norm(delta))
        segment=path[:i+1]-robot[:2]
        cross=np.abs(segment[:,0]*delta[1]-segment[:,1]*delta[0])/max(distance,1e-9)
        return delta,distance,float(cross.max()) if len(cross) else 0.0
    i_min=min(int(np.searchsorted(cumulative,.12)),len(path)-1)
    best=i_min
    for i in range(i_min,len(path)):
        if cumulative[i]>.50:break
        if chord(i)[2]<=.03:best=i
    delta,distance,crossmax=chord(best)
    heading=(math.atan2(delta[1],delta[0])-robot[2]+math.pi)%(2*math.pi)-math.pi
    if abs(heading)>math.radians(8):return {'action':'auto_survey','direction':'left' if heading>0 else 'right','angle_deg':min(45.,abs(math.degrees(heading)))}
    if distance<.10:raise Blocked('안전한 최소 이동 구간을 확보하지 못했습니다.')
    if crossmax>.03:raise Blocked('경로 곡률이 높아 직선 구간 실행을 차단했습니다.')
    return {'action':'auto_distance','distance_m':round(min(.50,distance),3)}

def run(text,pipeline,dry_run=False):
    token=getattr(pipeline,'cancel_generation',0)
    started=time.monotonic();last_frame=None;executed=0;fixed_goal=None
    try:
        for _ in range(20):
            if time.monotonic()-started>60:raise Blocked('자율주행 제한시간 초과')
            if getattr(pipeline,'cancel_generation',0)!=token:raise Blocked('사용자가 취소했습니다.')
            state=pipeline._request({'action':'status'},False)
            if not state.get('ok') or not state.get('scan_fresh') or not state.get('odom_fresh') or state.get('output_conflict') or state.get('is_docked') is not False or state.get('manual_button'):
                raise Blocked('로봇 연결·센서·도킹·수동 우선 조건을 만족하지 않습니다.')
            if executed and state.get('mode')!='auto':raise Blocked('수동 전환 또는 정지로 자율주행 취소')
            goal,frame=load_goal(text)
            if frame==last_frame:raise Blocked('새 관측 없이 다음 이동을 수행하지 않습니다.')
            if fixed_goal and math.hypot(goal['x']-fixed_goal['x'],goal['y']-fixed_goal['y'])>.4:raise Blocked('목적지 위치가 불안정합니다.')
            fixed_goal=fixed_goal or goal;last_frame=frame
            route=compute_path(fixed_goal);step=next_step(route,fixed_goal)
            if dry_run:return {'status':'planned','goal':fixed_goal,'next_step':step,'executed':False}
            if step is None:return {'status':'arrived','executed':bool(executed)}
            # Recheck observation freshness and cancellation after path computation.
            load_goal(text)
            if getattr(pipeline,'cancel_generation',0)!=token:raise Blocked('사용자가 취소했습니다.')
            response=pipeline._request(step,True)
            if not response.get('ok') or response.get('status')!='done':raise Blocked(str(response.get('message','구간 실행 실패')))
            executed+=1
        raise Blocked('자율주행 구간 수 제한')
    except Exception as e:
        if executed:pipeline._request({'action':'stop'},False)
        return {'status':'blocked','reason':str(e),'executed':bool(executed)}
