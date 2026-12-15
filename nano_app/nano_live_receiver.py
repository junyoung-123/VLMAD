#!/usr/bin/env python3
import json
import io,os,pickle,queue,socket,struct,threading,time,zlib
from pathlib import Path
import numpy as np,zmq
from PIL import Image,ImageDraw

ROOT=Path(__file__).resolve().parent
DATA=ROOT/"data"; DATA.mkdir(exist_ok=True)
HOST="0.0.0.0"; PORT=5578
ctx=zmq.Context(); pub=ctx.socket(zmq.PUB); pub.setsockopt(zmq.SNDHWM,4); pub.bind("tcp://127.0.0.1:5589")
depth_q=queue.Queue(maxsize=1)
latest_rgb=None
latest_rgb_lock=threading.Lock()
stats={"cam":0,"dep":0,"stereo":0,"t0":time.monotonic()}
stats_lock=threading.Lock()

def recvn(c,n):
    b=bytearray()
    while len(b)<n:
        x=c.recv(n-len(b))
        if not x: raise EOFError
        b.extend(x)
    return bytes(b)

def atomic(path,data):
    tmp=path.with_suffix(path.suffix+".tmp"); tmp.write_bytes(data); os.replace(tmp,path)

def publish(topic,data):
    try:pub.send_multipart([topic,data],flags=zmq.NOBLOCK)
    except zmq.Again:pass

def voxel_jpeg(dep,K):
    h,w=dep.shape
    yy,xx=np.indices((h,w))
    valid=np.isfinite(dep)&(dep>.15)&(dep<6.0)&((xx%3)==0)&((yy%3)==0)
    z=dep[valid]
    px=xx[valid]; py=yy[valid]
    cx=float(K[0,2]); cy=float(K[1,2]); fx=max(float(K[0,0]),1e-3); fy=max(float(K[1,1]),1e-3)
    x=(px-cx)*z/fx; y=(py-cy)*z/fy
    f=z; l=-x; u=-y
    keep=(f<6.0)&(np.abs(l)<3.2)&(u>-1.2)&(u<2.5)
    f,l,u,px,py=f[keep],l[keep],u[keep],px[keep],py[keep]
    global latest_rgb
    with latest_rgb_lock:
        rgb=None if latest_rgb is None else latest_rgb.copy()
    if rgb is not None:
        if rgb.shape[0]!=h or rgb.shape[1]!=w:
            rgb=np.asarray(Image.fromarray(rgb).resize((w,h),Image.Resampling.BILINEAR))
        cols=rgb[np.clip(py,0,h-1),np.clip(px,0,w-1)]
        cols=(cols.astype(np.float32)*0.92+18).clip(0,255).astype(np.uint8)
    else:
        # Stable spatial coloring fallback. Quantize 3D camera-space regions and
        # hash the cell id to a fixed bright RGB color. This is not semantic VFM,
        # but it separates nearby structures far better than one-color depth points.
        qf=np.floor(f/0.45).astype(np.int32)
        ql=np.floor((l+3.2)/0.40).astype(np.int32)
        qu=np.floor((u+1.2)/0.40).astype(np.int32)
        hid=(qf*73856093)^(ql*19349663)^(qu*83492791)
        r=((hid*37+83)&255).astype(np.uint8)
        g=((hid*57+149)&255).astype(np.uint8)
        b=((hid*97+211)&255).astype(np.uint8)
        cols=np.stack([r,g,b],axis=1)
        # keep colors bright enough on black background
        cols=(cols.astype(np.uint16)//2+96).clip(0,255).astype(np.uint8)
    if len(f)>14000:
        q=max(1,len(f)//14000)
        f,l,u,cols=f[::q],l[::q],u[::q],cols[::q]
    H,W=600,960
    can=np.zeros((H,W,3),np.uint8)
    sx=(W//2+(l-f*.18)*105).astype(np.int32)
    sy=(H-60-f*70-u*115).astype(np.int32)
    ok=(sx>=1)&(sx<W-1)&(sy>=1)&(sy<H-1)
    sx,sy,cols=sx[ok],sy[ok],cols[ok]
    can[sy,sx]=cols
    can[np.clip(sy+1,0,H-1),sx]=cols
    can[sy,np.clip(sx+1,0,W-1)]=cols
    im=Image.fromarray(can)
    dr=ImageDraw.Draw(im)
    dr.text((18,18),f"Nano LIVE RGB-colored voxels points={len(sx)}",fill=(235,235,235))
    dr.text((18,42),"spatially separated colors - semantic VFM pending",fill=(190,190,190))
    b=io.BytesIO(); im.save(b,"JPEG",quality=82); return b.getvalue()

def decode_depth(p):
    raw=zlib.decompress(p["depth_z"])
    dtype=np.float16 if p.get("depth_dtype")=="float16" else np.float32
    return np.frombuffer(raw,dtype).astype(np.float32).reshape(p["depth_shape"])

def write_status():
    with stats_lock:
        dt=max(time.monotonic()-stats["t0"],1e-6)
        text=f"camera_fps={stats['cam']/dt:.1f} voxel_fps={stats['dep']/dt:.1f} stereo_fps={stats['stereo']/dt:.1f} cam={stats['cam']} depth={stats['dep']} stereo={stats['stereo']} mono={time.monotonic():.3f}"
    atomic(DATA/"live_status.txt",text.encode())

def depth_worker():
    while True:
        p=depth_q.get()
        try:
            dep=decode_depth(p)
            vjpg=voxel_jpeg(dep,np.asarray(p["K"],np.float32))
            publish(b"depth_voxel_debug",vjpg)
            atomic(DATA/"depth_voxel_debug.jpg",vjpg)
            with stats_lock: stats["dep"]+=1
            write_status()
        except Exception:
            pass

threading.Thread(target=depth_worker,daemon=True).start()

def queue_depth(p):
    try:
        depth_q.put_nowait(p)
    except queue.Full:
        try:depth_q.get_nowait()
        except queue.Empty:pass
        try:depth_q.put_nowait(p)
        except queue.Full:pass

def serve():
    s=socket.socket(); s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1); s.bind((HOST,PORT)); s.listen(1)
    while True:
        c,a=s.accept(); c.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        c.settimeout(4.0)  # Drop an abandoned sender so reconnection can be accepted.
        with stats_lock:
            stats["cam"]=0; stats["dep"]=0; stats["stereo"]=0; stats["t0"]=time.monotonic()
        try:
            while True:
                n=struct.unpack("!Q",recvn(c,8))[0]
                p=pickle.loads(recvn(c,n))
                kind=p.get("kind","legacy")
                if kind=="camera":
                    jpg=p["rgb_jpeg"]
                    publish(b"camera",jpg)
                    atomic(DATA/"camera_latest.jpg",jpg)
                    try:
                        arr=np.asarray(Image.open(io.BytesIO(jpg)).convert("RGB")).copy()
                        global latest_rgb
                        with latest_rgb_lock: latest_rgb=arr
                    except Exception:
                        pass
                    with stats_lock:stats["cam"]+=1
                    write_status()
                elif kind=="depth":
                    queue_depth(p)
                elif kind=="scan":
                    rec={k:v for k,v in p.items() if k!="ranges_f32"};rec["received_at"]=time.time()
                    import base64
                    rec["ranges_f32_b64"]=base64.b64encode(p["ranges_f32"]).decode()
                    atomic(DATA/"scan_latest.json",json.dumps(rec).encode())
                elif kind=="battery":
                    rec={k:p.get(k) for k in ("percent","current_a","voltage_v","power_supply_status","age_s")}
                    rec["received_at"]=round(time.time(),2)
                    atomic(DATA/"robot_battery.json",json.dumps(rec).encode())
                elif kind=="stereo":
                    lj=p.get("left_jpeg"); rj=p.get("right_jpeg")
                    if lj is not None and rj is not None:
                        atomic(DATA/"stereo_left_latest.jpg",lj)
                        atomic(DATA/"stereo_right_latest.jpg",rj)
                        with stats_lock: stats["stereo"]+=1
                        write_status()
                else:
                    jpg=p.get("rgb_jpeg")
                    if jpg is not None:
                        publish(b"camera",jpg); atomic(DATA/"camera_latest.jpg",jpg)
                        with stats_lock:stats["cam"]+=1
                    if "depth_z" in p: queue_depth(p)
                    write_status()
        except Exception:
            try:c.close()
            except Exception:pass

if __name__=="__main__":serve()
