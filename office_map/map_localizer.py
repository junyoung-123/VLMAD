"""Office map localizer (2026-11-12). READ-ONLY: never sends motion.
Estimates the robot pose on the PLY-derived office map (office_map/) from LiDAR scans + gateway odometry.
Model: map_xy = t + k*R(theta)*odom_xy  (k = map units per metre, PLY scale is unverified).
Writes data/map_pose.json. A manual hint (data/map_pose_hint.json, set by tapping the map in the GUI)
restricts the search around the tapped pose."""
import json,base64,socket,time,math,uuid,os
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;DATA=HERE/'data';MAPD=HERE/'office_map'
OUT=DATA/'map_pose.json';HINT=DATA/'map_pose_hint.json';RELOC=DATA/'map_relocalize.json';DOCK=MAPD/'dock_pose.json'
z=np.load(MAPD/'office_map_loc.npz');LIK=z['lik'];LIKC=z['lik_coarse'][::2,::2];RES=float(z['res']);ORG=z['origin']
H,W=LIK.shape
KFIX=float(z['k_fixed']) if 'k_fixed' in z.files else None   # metric scale from LiDAR-map registration

def robot():
    try:
        from nano_robot_endpoint_20261016 import current_robot;return current_robot()
    except Exception:return ('192.0.2.10',5566)

def status(sock):
    rid='maploc'+uuid.uuid4().hex[:6];sock.sendto(json.dumps({'action':'status','id':rid}).encode(),robot())
    end=time.time()+1.0
    while time.time()<end:
        try:d,_=sock.recvfrom(8192)
        except socket.timeout:break
        o=json.loads(d.decode())
        if o.get('id')==rid:return o
    return None

def scan_points():
    rec=json.loads((DATA/'scan_latest.json').read_text())
    if time.time()-float(rec['received_at'])>1.0:return None
    r=np.frombuffer(base64.b64decode(rec['ranges_f32_b64']),np.float32).astype(float)
    a=rec['angle_min']+np.arange(len(r))*rec['angle_increment']
    ok=np.isfinite(r)&(r>=0.15)&(r<=8.0);a=a[ok]+math.pi/2;r=r[ok]
    return np.c_[r*np.cos(a)-0.04,r*np.sin(a)]

def to_odom(p,pose):
    x,y,yw=pose;c,s=math.cos(yw),math.sin(yw);return p@np.array([[c,s],[-s,c]])+[x,y]

def thin(p,cell=0.06):
    k=np.round(p/cell).astype(np.int64);_,i=np.unique(k[:,0]*100003+k[:,1],return_index=True);return p[i]

def score(p,t,th,k,L=LIK,res=RES):
    c,s=math.cos(th),math.sin(th);q=(p@np.array([[c,s],[-s,c]]))*k+t
    j=((q[:,0]-ORG[0])/res).astype(int);i=((q[:,1]-ORG[1])/res).astype(int)
    m=(i>=0)&(i<L.shape[0])&(j>=0)&(j<L.shape[1])
    return float(L[i[m],j[m]].sum())/len(p)

def fft_search(p,ks,ths,L=LIKC,res=RES*2,window=None):
    """exhaustive translation search per (k,theta) using FFT cross-correlation (numpy only)."""
    sh=(L.shape[0]+64,L.shape[1]+64);FL=None;res_list=[]
    for k in ks:
        for th in ths:
            c,s=math.cos(th),math.sin(th);q=(p@np.array([[c,s],[-s,c]]))*k
            qi=np.round(q/res).astype(int);mn=qi.min(0);mx=qi.max(0);kh,kw=mx[1]-mn[1]+1,mx[0]-mn[0]+1
            shape=(L.shape[0]+kh,L.shape[1]+kw)
            if FL is None or FL[0]!=shape:FL=(shape,np.fft.rfft2(L,shape))
            K=np.zeros((kh,kw));np.add.at(K,(qi[:,1]-mn[1],qi[:,0]-mn[0]),1)
            S=np.fft.irfft2(FL[1]*np.conj(np.fft.rfft2(K,shape)),shape)  # S[oi,oj]=sum L[oi+a,oj+b]K[a,b]
            S=S[:L.shape[0],:L.shape[1]]
            if window is not None:
                (ci,cj,rad)=window;ci+=mn[1];cj+=mn[0];M=np.full(S.shape,-1e9)
                M[max(0,ci-rad):ci+rad+1,max(0,cj-rad):cj+rad+1]=0;S=S+M
            i,j=np.unravel_index(np.argmax(S),S.shape)
            res_list.append((S[i,j]/len(p),k,th,np.array([(j-mn[0])*res+ORG[0],(i-mn[1])*res+ORG[1]])))
    return sorted(res_list,key=lambda r:-r[0])

def refine(p,t,th,k,steps=((0.10,math.radians(3),0.02),(0.04,math.radians(1),0.01),(0.015,math.radians(0.4),0.0))):
    best=score(p,t,th,k)
    for dt,dth,dk in steps:
        improved=True
        while improved:
            improved=False
            for d in ((dt,0,0,0),(-dt,0,0,0),(0,dt,0,0),(0,-dt,0,0),(0,0,dth,0),(0,0,-dth,0),(0,0,0,dk),(0,0,0,-dk)):
                if d[3]==0 and (d[0],d[1],d[2])==(0,0,0):continue
                t2=t+[d[0],d[1]];th2=th+d[2];k2=k if KFIX else min(1.25,max(0.75,k+d[3]))
                s=score(p,t2,th2,k2)
                if s>best+1e-4:best,t,th,k,improved=s,t2,th2,k2,True
    return best,t,th,k

def distinct_second(cands,best,min_d=0.6,min_a=math.radians(25)):
    for c in cands[1:]:
        da=abs((c[2]-best[2]+math.pi)%(2*math.pi)-math.pi)
        if np.hypot(*(c[3]-best[3]))>min_d or da>min_a:return c[0]
    return 0.0

def main():
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.settimeout(0.4)
    frames=[];T=None;k_est=None;last_global=0;last_ref=0;hint_mtime=None;state={'localized':False,'note':'초기화'}
    last_key=None
    prev_po=None;low=0;bad=0;kidnap_note=None;outage_since=None;sfail=0
    resume=None
    try:
        old_state=json.loads(OUT.read_text())
        if old_state.get('localized') and old_state.get('T') and time.time()-float(old_state.get('updated_at',0))<600:resume=old_state
    except Exception:pass
    def overlap(a,b,cell=0.10):
        """fraction of points in a that have a point of b within ~cell (both in the odom frame)."""
        if a is None or b is None or len(a)==0 or len(b)==0:return 1.0
        kb=set(map(tuple,np.floor(b/cell).astype(int)));ka=np.floor(a/cell).astype(int);hit=0
        for x,y in ka:
            if any((x+dx,y+dy) in kb for dx in (-1,0,1) for dy in (-1,0,1)):hit+=1
        return hit/len(ka)
    while True:
        time.sleep(0.4)
        try:st=status(sock)
        except OSError:st=None
        # 2026-11-12: a long-lived UDP socket was seen stuck (every status None while a fresh socket worked):
        # recreate it after 3 consecutive failures.
        sfail=0 if st is not None else sfail+1
        if sfail>=3:
            try:sock.close()
            except Exception:pass
            sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.settimeout(0.4);sfail=0
        p=None
        try:p=scan_points()
        except Exception:pass
        if st is None or p is None or not st.get('pose_odom'):
            # 2026-11-12: keep the GUI informed (fresh updated_at) and remember the outage so the pose is
            # re-acquired first thing when the robot / LiDAR comes back.
            outage_since=outage_since or time.time()
            why='로봇 연결 끊김' if st is None else 'LiDAR 스캔 없음'
            state=dict(state,localized=False,note=why+' · 연결되면 위치부터 다시 찾습니다',updated_at=time.time())
            write(state);continue
        if outage_since:
            # data is back: re-check the old transform first, otherwise search the whole map right away
            if time.time()-outage_since>3:
                frames=[];last_key=None;last_global=0;kidnap_note=time.time()
                if T is not None:state={'localized':True,'source':state.get('source','resume'),'note':'재연결 후 위치 확인'};last_ref=0;bad=3   # one bad match -> full search
            outage_since=None
        pose=st['pose_odom'];po=to_odom(p,pose)
        if resume is not None:
            # 2026-11-12: service restart -> keep the previous map<-odom transform if the robot has not moved meanwhile
            ro=resume.get('odom') or [1e9,1e9,0]
            if math.hypot(pose[0]-ro[0],pose[1]-ro[1])<0.10 and abs((pose[2]-ro[2]+math.pi)%(2*math.pi)-math.pi)<math.radians(5):
                tt=resume['T'];T=(np.array(tt[:2]),tt[2],tt[3]);k_est=tt[3]
                state={'localized':True,'source':resume.get('source','resume'),'note':'재시작 전 위치 유지'};last_ref=0
            resume=None
        # 2026-11-12 kidnap detection: if the scan stops agreeing with the previous scan in the odom frame
        # (robot lifted/carried: wheels do not see the motion), drop the pose and relocalise from scratch.
        near=thin(po[np.hypot(p[:,0],p[:,1])<4.0],0.05)
        ov=overlap(near,prev_po);prev_po=near
        low=low+1 if ov<0.35 else 0
        if low>=2 and (T is not None or frames):
            T=None;frames=[];last_key=None;last_global=0;low=0;bad=0
            kidnap_note=time.time()
            state={'localized':False,'note':f'로봇이 들려 옮겨진 것 같음 (스캔 일치 {ov:.2f}) · 내려놓으면 자동 재탐색'}
            write(dict(state,updated_at=time.time(),docked=st.get('is_docked')));continue
        # keyframe submap (last ~25 keyframes)
        if last_key is None or math.hypot(pose[0]-last_key[0],pose[1]-last_key[1])>0.15 or abs((pose[2]-last_key[2]+math.pi)%(2*math.pi)-math.pi)>math.radians(12):
            frames.append(thin(po,0.05));frames=frames[-25:];last_key=pose
        sub=thin(np.vstack(frames+[po]),0.06)
        now=time.time()
        # GUI "재위치 추정" button: forget the pose, search again from the current scan
        try:
            mt=RELOC.stat().st_mtime
            if mt!=getattr(main,'reloc_mtime',None):
                first=getattr(main,'reloc_mtime',None) is None;main.reloc_mtime=mt
                if not first or time.time()-mt<5:
                    T=None;frames=[];last_key=None;last_global=0;kidnap_note=time.time();low=0;bad=0
                    state={'localized':False,'note':'재위치 추정 요청 · 현재 스캔으로 탐색 중'}
        except FileNotFoundError:pass
        # manual hint
        hint=None
        try:
            mt=HINT.stat().st_mtime
            if mt!=hint_mtime:hint_mtime=mt;hint=json.loads(HINT.read_text());T=None;k_est=None
        except Exception:pass
        if hint is None and T is None and st.get('is_docked') and DOCK.exists() and not state.get('dock_tried'):
            # 2026-11-12: docked robot -> start from the registered dock pose (manual-hint path, fixed scale)
            try:hint=dict(json.loads(DOCK.read_text()),source='dock')
            except Exception:hint=None
        if not st.get('is_docked'):state.pop('dock_tried',None)
        if hint is not None:
            # hint gives robot pose on map: x,y,yaw(map frame). theta = yaw - odom yaw.
            th0=hint['yaw']-pose[2];k0=KFIX or hint.get('k',1.0)
            ths=[th0+math.radians(d) for d in range(-20,21,4)]
            c,s=math.cos(th0),math.sin(th0);t0=np.array([hint['x'],hint['y']])-k0*np.array([c*pose[0]-s*pose[1],s*pose[0]+c*pose[1]])
            ci=int((t0[1]-ORG[1])/(RES*2));cj=int((t0[0]-ORG[0])/(RES*2))
            cands=fft_search(sub,[KFIX] if KFIX else [0.9,1.0,1.1],ths,window=(ci,cj,10))
            b=cands[0];sc,t,th,k=refine(sub,b[3],b[2],b[1])
            src=hint.get('source','manual_hint')
            if src=='dock' and sc<0.45:
                state={'localized':False,'dock_tried':True,'note':f'도크 기준 매칭 실패 (점수 {sc:.2f}) · 지도를 끌어서 위치 지정'}
            else:
                T=(t,th,k);k_est=k;state={'localized':True,'source':src,'note':'도크 기준' if src=='dock' else '터치 위치 기준 보정','dock_tried':src=='dock'};last_ref=now
        elif T is None and now-last_global>(3 if kidnap_note else 8) and len(sub)>=40 and low==0:
            last_global=now
            ks=[KFIX] if KFIX else ([k_est] if k_est else [0.85,0.95,1.05,1.15])
            # 2026-11-12: try the CURRENT scan alone first (a submap can be corrupted by odometry while the robot
            # was carried), then the keyframe submap; keep whichever is more certain.
            single=thin(po,0.06);best=None
            for pts,multi in ((single,False),(sub,True)):
                if multi and len(frames)<4:continue
                cands=fft_search(pts,ks,[math.radians(a) for a in range(0,360,3)])
                b=cands[0];sc_,t_,th_,k_=refine(pts,b[3],b[2],b[1]);r_=b[0]/max(distinct_second(cands,b),1e-6)
                ok_=(sc_>=0.55 and r_>=1.12) if multi else (sc_>=0.60 and r_>=1.35)
                if best is None or (ok_,sc_*r_)>(best[0],best[1]*best[2]):best=(ok_,sc_,r_,t_,th_,k_,multi)
            accept,sc,ratio,t,th,k,multi=best
            if not accept:frames=frames[-1:]      # drop possibly inconsistent history; rebuild from here
            if accept:
                T=(t,th,k);k_est=k;kidnap_note=None;bad=0
                state={'localized':True,'source':'global','note':'자동 위치 인식'+('' if multi else ' (단일 스캔)')}
            else:
                state={'localized':False,'note':f'위치 후보 불확실 (점수 {sc:.2f}, 2위 대비 {ratio:.2f}배) · 로봇을 조금 움직이거나 지도를 끌어서 위치 지정',
                       'candidate':{'x':float(t[0]+k*(math.cos(th)*pose[0]-math.sin(th)*pose[1])),'y':float(t[1]+k*(math.sin(th)*pose[0]+math.cos(th)*pose[1])),'yaw':float(th+pose[2])}}
        elif T is not None and now-last_ref>1.5:
            last_ref=now;sc,t,th,k=refine(sub,T[0],T[1],T[2],steps=((0.04,math.radians(1),0.0),(0.015,math.radians(0.4),0.0)))
            T=(t,th,k);state['score']=round(sc,3)
            bad=bad+1 if sc<0.45 else 0
            if sc<0.35 or bad>=4:
                state={'localized':False,'note':f'매칭 점수 낮음 {sc:.2f} · 위치 재탐색'};T=None;frames=frames[-1:];last_global=0;bad=0
        if T is not None:
            t,th,k=T;c,s=math.cos(th),math.sin(th)
            state.update(x=float(t[0]+k*(c*pose[0]-s*pose[1])),y=float(t[1]+k*(s*pose[0]+c*pose[1])),yaw=float(th+pose[2]),k=round(k,3),
                         T=[float(t[0]),float(t[1]),float(th),float(k)],odom=list(pose))
        state['updated_at']=now;state['docked']=st.get('is_docked');write(state)

def write(state):
    tmp=OUT.with_suffix('.tmp');tmp.write_text(json.dumps(state,ensure_ascii=False));os.replace(tmp,OUT)

if __name__=='__main__':main()
