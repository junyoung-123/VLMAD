"""Camera + LiDAR fusion on the Nano (2026-11-10). Read-only; no motion.

Geometry from the TurtleBot4 TF tree / camera_info (measured 2026-11-10):
  base_link -> rplidar_link              : t=(-0.040, 0, 0.193), yaw +90 deg
  base_link -> oakd_rgb_camera_optical   : t=(-0.060, 0, 0.244), R = [[0,0,1],[-1,0,0],[0,-1,0]]
  /oakd/rgb/preview/camera_info (640x360): fx=512.24 fy=512.07 cx=321.61 cy=184.38
Distances always come from LiDAR; the VLM only says *what* is where in the image.
"""
import base64,json,math,time
from pathlib import Path
import numpy as np

DATA=Path(__file__).resolve().parent/'data'
W,H=640,360
FX,FY,CX,CY=512.24,512.07,321.61,184.38
LIDAR_T=np.array([-0.040,0.0,0.193]);LIDAR_YAW=math.radians(90.0)
CAM_T=np.array([-0.060,0.0,0.244])
CAM_R=np.array([[0,0,1],[-1,0,0],[0,-1,0]],float)   # optical -> base

def bearing_from_u(u):
    """Image column (pixels) -> bearing in base_link degrees (+left)."""
    return math.degrees(math.atan2(CX-u,FX))

def load_scan(max_age=1.0,data=DATA):
    rec=json.loads((Path(data)/'scan_latest.json').read_text())
    age=time.time()-float(rec['received_at'])
    if not 0<=age<=max_age:raise ValueError(f'LiDAR 스캔이 오래됐습니다 ({age:.1f}s).')
    r=np.frombuffer(base64.b64decode(rec['ranges_f32_b64']),np.float32).astype(float)
    a=rec['angle_min']+np.arange(len(r))*rec['angle_increment']
    ok=np.isfinite(r)&(r>=rec['range_min'])&(r<=min(rec['range_max'],12.0))
    return a[ok],r[ok],age

def points_base(scan=None):
    a,r,_=scan or load_scan()
    a=a+LIDAR_YAW
    return np.c_[r*np.cos(a)+LIDAR_T[0],r*np.sin(a)+LIDAR_T[1],np.full_like(r,LIDAR_T[2])]

def project(pb):
    """base_link points -> (u,v,depth) for points in front of the camera."""
    pc=(pb-CAM_T)@CAM_R      # == CAM_R.T @ (p-t) per row
    z=pc[:,2];m=z>0.15
    u=FX*pc[m,0]/z[m]+CX;v=FY*pc[m,1]/z[m]+CY
    inside=(u>=0)&(u<W)
    return u[inside],v[inside],z[m][inside],pb[m][inside]

def sectors(scan=None):
    """Nearest obstacle per robot-frame sector, distance from base_link centre (m)."""
    pb=points_base(scan);d=np.hypot(pb[:,0],pb[:,1]);ang=np.degrees(np.arctan2(pb[:,1],pb[:,0]))
    out={}
    for name,sel in (('정면',np.abs(ang)<20),('왼쪽 앞',(ang>=20)&(ang<60)),('왼쪽',(ang>=60)&(ang<120)),
                     ('뒤',np.abs(ang)>=150),('오른쪽',(ang<=-60)&(ang>-120)),('오른쪽 앞',(ang<=-20)&(ang>-60))):
        out[name]=round(float(d[sel].min()),2) if sel.any() else None
    return out

def box_distance(box,scan=None):
    """box = [x1,y1,x2,y2] in 0-1000 normalized image coords -> LiDAR range/bearing of what is inside it.

    Uses LiDAR points whose image column falls in the central 80% of the box width.
    Returns dict(distance_m, bearing_deg, points) or None if the LiDAR plane misses the box.
    """
    u,v,z,pb=project(points_base(scan))
    x1,x2=box[0]*W/1000,box[2]*W/1000;m=(x2-x1)*0.1
    sel=(u>=x1+m)&(u<=x2-m)
    if sel.sum()<3:sel=(u>=x1-4)&(u<=x2+4)          # narrow objects (fire extinguisher, bottle): full width +-4 px
    if sel.sum()<3:return None
    d=np.hypot(pb[sel,0],pb[sel,1])
    near=d<=np.percentile(d,20)+0.15          # nearest surface cluster in that column band
    ang=np.degrees(np.arctan2(pb[sel][near,1],pb[sel][near,0]))
    return {'distance_m':round(float(np.median(d[near])),2),'bearing_deg':round(float(np.median(ang)),1),
            'points':int(near.sum())}

CAM_HEIGHT=CAM_T[2]
def ground_distance(box):
    """Range/bearing from where the box touches the floor (camera height 0.244 m, optical axis level).
    Used when the LiDAR plane (19 cm) misses the object. None if the bottom edge is not below the horizon."""
    v=box[3]*H/1000.0;u=(box[0]+box[2])/2*W/1000.0
    if v<CY+8:return None
    z=FY*CAM_HEIGHT/(v-CY);x=-(u-CX)*z/FX            # optical depth, lateral (+left)
    bx,by=z+CAM_T[0],x
    d=math.hypot(bx,by)
    if not 0.2<d<6.0:return None
    return {'distance_m':round(d,2),'bearing_deg':round(math.degrees(math.atan2(by,bx)),1)}

def summary_text(scan=None):
    s=sectors(scan)
    return 'LiDAR 실측 최근접 거리(로봇 중심 기준): '+', '.join(f'{k} {v:.2f}m' if v is not None else f'{k} 없음' for k,v in s.items())

def overlay(image_bytes,scan=None,out=None):
    """Draw LiDAR points on the camera frame (red=near, green=far). Returns JPEG bytes."""
    import io
    from PIL import Image,ImageDraw
    u,v,z,pb=project(points_base(scan));d=np.hypot(pb[:,0],pb[:,1])
    im=Image.open(io.BytesIO(image_bytes)).convert('RGB');dr=ImageDraw.Draw(im)
    for uu,vv,dd in zip(u,v,d):
        t=max(0.0,min(1.0,(dd-0.3)/2.7));c=(int(255*(1-t)),int(255*t),40)
        dr.ellipse([uu-3,vv-3,uu+3,vv+3],fill=c)
    b=io.BytesIO();im.save(b,'JPEG',quality=85)
    if out:Path(out).write_bytes(b.getvalue())
    return b.getvalue()


SPATIAL=r'돌아도|회전해도|해도\s*돼|움직여도|장애물|막혀|막혔|비어|빈\s*공간|공간|가도\s*돼|가도\s*되|갈\s*수|지나갈|거리|몇\s*m|몇\s*미터|얼마나\s*(?:멀|가까)|가까|부딪|충돌|obstacle|blocked|clear|distance|how\s+far'
# control_gateway / mode_policy footprint model (2026-11-10): robot radius 0.171 m,
# forward/back need >0.10 m free ahead/behind the body edge, turning needs >0.05 m all around.
ROBOT_RADIUS,SIDE_MARGIN,STOP_GAP,TURN_GAP=0.171,0.02,0.10,0.05
FORWARD_LIMIT=BACK_LIMIT=ROBOT_RADIUS+STOP_GAP   # equivalent centre distance (0.271 m)
TURN_LIMIT=ROBOT_RADIUS+TURN_GAP                 # 0.221 m

def body_gap(action,scan=None):
    """Same rule as the robot gateway: free distance between body edge and nearest return on the swept path (inf = clear)."""
    pb=points_base(scan);x,y=pb[:,0],pb[:,1];R=ROBOT_RADIUS
    if action in ('forward','back'):
        along=x if action=='forward' else -x
        m=(np.abs(y)<=R+SIDE_MARGIN)&(along>0)
        if not m.any():return float('inf')
        return float((along[m]-np.sqrt(np.clip(R*R-y[m]**2,0,None))).min())
    return float((np.hypot(x,y)-R).min()) if len(x) else float('inf')

def can_move(action,scan=None):
    g=body_gap(action,scan);return g>(TURN_GAP if action in ('left','right','turn') else STOP_GAP),g

# 2026-11-12 pre-planning: never command a straight move that the gateway would have to cut short.
PLAN_STOP_GAP=STOP_GAP+0.05     # aim to finish 0.15 m from the body edge (gateway stops at 0.10 m)
PLAN_TURN_GAP=TURN_GAP+0.03     # and keep >=0.08 m all round so the robot can still turn afterwards

def _turn_gap_at(x,y,shift):
    return float((np.hypot(x-shift,y)-ROBOT_RADIUS).min()) if len(x) else float('inf')

def plan_straight(distance_m,scan=None,keep_turn_room=True):
    """Largest |d|<=|distance_m| whose END pose keeps PLAN_STOP_GAP on the travel side and turning room.
    Returns (allowed_signed_m, info dict)."""
    sg=1.0 if distance_m>=0 else -1.0;want=abs(float(distance_m))
    pb=points_base(scan);x,y=pb[:,0],pb[:,1]
    path=body_gap('forward' if sg>0 else 'back',scan)
    turn_now=_turn_gap_at(x,y,0.0)
    need_turn=min(PLAN_TURN_GAP,turn_now) if keep_turn_room else -1.0   # map-route mid legs: corridor/stop checks only
    lim=want if not math.isfinite(path) else max(0.0,min(want,path-PLAN_STOP_GAP))
    d=0.0;step=0.01
    while d+step<=lim+1e-9 and _turn_gap_at(x,y,sg*(d+step))>=need_turn-1e-6:d+=step
    if lim-d<step and _turn_gap_at(x,y,sg*lim)>=need_turn-1e-6:d=lim
    why='경로 정지여유' if d>=lim-1e-6 else '회전여유'
    return round(sg*d,3),{'path_gap':path,'turn_now':turn_now,'turn_end':_turn_gap_at(x,y,sg*d),'reason':why}

def back_off_for_turn(scan=None,max_m=0.5):
    """Smallest reverse distance that restores PLAN_TURN_GAP all round (None if not possible within max_m)."""
    pb=points_base(scan);x,y=pb[:,0],pb[:,1];bg=body_gap('back',scan)
    d=0.0
    while d<=max_m+1e-9:
        if math.isfinite(bg) and bg-d<PLAN_STOP_GAP:return None
        if _turn_gap_at(x,y,-d)>=PLAN_TURN_GAP:return round(d,2)
        d+=0.01
    return None

def spatial_answer(question,scan=None):
    """Deterministic LiDAR answer for distance/obstacle/free-space questions, or None if not spatial."""
    import re
    q=str(question).lower()
    if not re.search(SPATIAL,q):return None
    s=sectors(scan)
    if re.search(r'뒤|후방|back|behind',q):keys=['뒤']
    elif re.search(r'왼|좌|left',q):keys=['왼쪽 앞','왼쪽']
    elif re.search(r'오른|우측|right',q):keys=['오른쪽 앞','오른쪽']
    elif re.search(r'주변|사방|around|전체|모든',q):keys=list(s)
    else:keys=['정면']
    parts=[]
    for k in keys:
        d=s.get(k)
        if d is None:parts.append(f'{k}: LiDAR 반사 없음(측정 범위 밖)');continue
        state='매우 가까운 장애물' if d<0.5 else '장애물 있음' if d<1.0 else '1m 이상 비어 있음'
        parts.append(f'{k} {d:.2f}m → {state}')
    text='LiDAR 실측: '+', '.join(parts)+'.'
    if re.search(r'가도\s*돼|가도\s*되|갈\s*수|지나갈|전진|후진|돌아도|회전',q):
        if '뒤' in keys:act,what,lim='back','후진',STOP_GAP
        elif re.search(r'돌|회전|turn',q):act,what,lim='turn','제자리 회전(360° 몸체 기준)',TURN_GAP
        else:act,what,lim='forward','전진',STOP_GAP
        ok,g=can_move(act,scan)
        gtxt='경로에 장애물 없음' if not math.isfinite(g) else f'몸체와 {max(g,0):.2f}m'
        text+=f' {what} {"가능" if ok else "불가"} ({gtxt}, 안전여유 {lim:.2f}m 기준).'
    return text
