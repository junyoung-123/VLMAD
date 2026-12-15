#!/usr/bin/env python3
import io,json,os,sys,time
from pathlib import Path
import cv2
import numpy as np

APP=Path('/home/sequororin/nano_app')
DATA=APP/'data'
ROOT=Path('/home/sequororin/vfm_실험/sequor_vfm_deploy_fresh')
CKPT=Path('/home/sequororin/vfm_실험/checkpoints/general_vfm_v2')
sys.path.insert(0,str(ROOT)); os.chdir(ROOT)
from vfm_deploy.deployer_open3d_stereo import VFMDeployer

LEFT=DATA/'stereo_left_latest.jpg'; RIGHT=DATA/'stereo_right_latest.jpg'
STATUS=DATA/'semantic_vfm_status.json'
PC_PUSH=os.getenv('VFM_VIEWER_PUSH','tcp://127.0.0.1:5588')

def atomic_json(obj):
    p=STATUS.with_suffix('.json.tmp'); p.write_text(json.dumps(obj,ensure_ascii=False)); os.replace(p,STATUS)

tax=json.loads((CKPT/'taxonomy.json').read_text())
n=int(tax.get('model_num_classes',121))
names=list(tax.get('class_names',[]))
if len(names)<n: names += [f'class_{i}' for i in range(len(names),n)]
colors=np.asarray(tax.get('colors',[]),dtype=np.uint8)
if colors.ndim!=2 or colors.shape[1]!=3: colors=np.zeros((0,3),np.uint8)
if len(colors)<n:
    extra=np.zeros((n-len(colors),3),np.uint8)
    for j in range(len(extra)):
        i=j+len(colors); extra[j]=[(37*i+83)%256,(67*i+149)%256,(97*i+211)%256]
    colors=np.concatenate([colors,extra],0)
colors=colors[:n]

SNAP=DATA/'semantic_occ_latest.npz'
atomic_json({'state':'loading','checkpoint':str(CKPT),'classes':n,'snapshot':str(SNAP)})
v=VFMDeployer(str(CKPT),False,show_vis=False,use_fp16=True,use_tensorrt=False)
atomic_json({'state':'waiting_stereo','checkpoint':str(CKPT),'classes':n,'snapshot':str(SNAP)})
last=None; frames=0; sent=0; dropped=0
while True:
    try:
        if not LEFT.exists() or not RIGHT.exists(): time.sleep(.15); continue
        sig=(LEFT.stat().st_mtime_ns,RIGHT.stat().st_mtime_ns)
        if sig==last: time.sleep(.03); continue
        last=sig
        source_stamp=min(sig)/1e9
        l=cv2.imread(str(LEFT),cv2.IMREAD_COLOR); r=cv2.imread(str(RIGHT),cv2.IMREAD_COLOR)
        if l is None or r is None: time.sleep(.05); continue
        rgb=cv2.cvtColor(l,cv2.COLOR_BGR2RGB)
        t0=time.monotonic()
        preds=v.forward(rgb,cv2.cvtColor(r,cv2.COLOR_BGR2RGB))
        occ=preds['occ_results'][0].detach().cpu().numpy().astype(np.uint16)
        valid=(occ!=int(v.empty_index))&(occ!=255)
        # Persist the model output only; no constant 3D render or ZMQ traffic.
        # 255 and empty_index retain their distinct raw IDs, not assumed free.
        tmp=SNAP.with_suffix('.npz.tmp')
        with tmp.open('wb') as f:
            np.savez_compressed(f,semantic=occ,empty_index=np.int32(v.empty_index),
                class_names=np.asarray(names,dtype='U64'),
                pc_range=np.asarray(v.pc_range,np.float32),
                voxel_size=np.asarray(v.voxel_size,np.float32),
                completed_at=np.float64(time.time()),
                source_stamp=np.float64(source_stamp),
                calibration_verified=np.bool_(False),
                frame=np.int64(frames))
        os.replace(tmp,SNAP)
        sent+=1
        measured_voxels=0
        ids,cnt=np.unique(occ[valid],return_counts=True) if valid.any() else (np.array([],int),np.array([],int))
        order=np.argsort(cnt)[::-1][:10] if len(cnt) else []
        top=[{'id':int(ids[i]),'name':names[int(ids[i])] if int(ids[i])<len(names) else str(int(ids[i])),'voxels':int(cnt[i])} for i in order]
        frames+=1
        atomic_json({'state':'live','frame':frames,'infer_s':round(time.monotonic()-t0,3),'occupied_voxels':int(valid.sum()),'rgb_measured_voxels':int(measured_voxels),
            'viewer_sent':sent,'viewer_dropped':dropped,'snapshot':str(SNAP),'top_classes':top,'checkpoint':'general_vfm_v2','classes':n})
    except Exception as e:
        atomic_json({'state':'error','error':repr(e),'frame':frames,'snapshots_written':sent})
        time.sleep(.5)
