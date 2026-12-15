"""Build office map assets from the 3DGS PLY (2026-11-12). Usage: python3 build_map.py [rot_deg]"""
import sys,json,numpy as np
from PIL import Image
from scipy import ndimage
ROT=float(sys.argv[1]) if len(sys.argv)>1 else 0.0
f='/home/hwang/Downloads/orange_office_sfm_3DGS.ply'
raw=open(f,'rb').read(20000);h0=raw.index(b'end_header\n')+11
props=[l.split()[-1].decode() for l in raw[:h0].split(b'\n') if l.startswith(b'property')]
d=np.memmap(f,dtype='<f4',mode='r',offset=h0,shape=(1460427,len(props)));P={p:i for i,p in enumerate(props)}
xyz=np.array(d[:,[P['x'],P['y'],P['z']]],float);op=1/(1+np.exp(-np.array(d[:,P['opacity']])))
sc=np.exp(np.array(d[:,[P['scale_0'],P['scale_1'],P['scale_2']]])).max(1)
rgb=np.clip(0.5+0.28209479*np.array(d[:,[P['f_dc_0'],P['f_dc_1'],P['f_dc_2']]]),0,1)
m=(op>0.35)&(sc<np.percentile(sc,97));xyz,rgb,op=xyz[m],rgb[m],op[m]
rng=np.random.default_rng(1);pts=xyz[(xyz[:,1]>1.0)&(xyz[:,1]<1.6)];best=(0,None,None)
for _ in range(800):
    s=pts[rng.choice(len(pts),3,replace=False)];n=np.cross(s[1]-s[0],s[2]-s[0])
    if np.linalg.norm(n)<1e-9:continue
    n/=np.linalg.norm(n)
    if abs(n[1])<0.95:continue
    c=(np.abs((pts-s[0])@n)<0.02).sum()
    if c>best[0]:best=(c,n,s[0])
_,n,p0=best;n=n if n[1]>0 else -n;up=-n
a=np.cross(up,[0,0,1.]);a/=np.linalg.norm(a);b=np.cross(up,a)
if np.dot(np.cross(a,b),up)<0:b=-b
t=np.radians(ROT);a,b=np.cos(t)*a+np.sin(t)*b,-np.sin(t)*a+np.cos(t)*b   # yaw-align walls with the image axes
R=np.stack([a,b,up]);u,v,h=((xyz-p0)@R.T).T
keep=(h>-0.15)&(h<2.3)
lo=np.percentile(np.c_[u,v][keep],0.3,axis=0)-0.3;hi=np.percentile(np.c_[u,v][keep],99.7,axis=0)+0.3
res=0.025;W,H=((hi-lo)/res).astype(int)+1
sel=keep&(u>lo[0])&(u<hi[0])&(v>lo[1])&(v<hi[1])
ci=((v[sel]-lo[1])/res).astype(int);cj=((u[sel]-lo[0])/res).astype(int);hh=h[sel];cc=rgb[sel]
o=np.argsort(hh);img=np.zeros((H,W,3));hz=np.full((H,W),-9.);img[ci[o],cj[o]]=cc[o];hz[ci[o],cj[o]]=hh[o];known=hz>-9
for _ in range(3):
    acc=np.zeros_like(img);cnt=np.zeros((H,W))
    for di in (-1,0,1):
        for dj in (-1,0,1):acc+=np.roll(np.roll(img*known[...,None],di,0),dj,1);cnt+=np.roll(np.roll(known,di,0),dj,1)
    fill=(~known)&(cnt>=3);img[fill]=acc[fill]/cnt[fill][:,None];known=known|fill
shade=np.clip(0.75+0.25*np.clip(hz,0,1.5)/1.5,0,1)
ob=np.zeros((H,W));bs=sel&(h>0.05)&(h<0.45)
np.add.at(ob,(((v[bs]-lo[1])/res).astype(int),((u[bs]-lo[0])/res).astype(int)),op[bs])
occ=ob>=0.8;occ=ndimage.binary_opening(occ,iterations=1)|(ndimage.binary_closing(occ,iterations=1)&occ)
area=ndimage.binary_opening(ndimage.binary_fill_holes(ndimage.binary_closing(known,iterations=14)),iterations=4)
dist=ndimage.distance_transform_edt(~occ)*res
np.savez_compressed('office_map_loc.npz',lik=np.exp(-(dist/0.06)**2/2).astype(np.float32),lik_coarse=np.exp(-(dist/0.12)**2/2).astype(np.float32),
                    occ=occ,area=area,res=res,origin=lo)
# clean plan (image row 0 = max v)
dense=ndimage.uniform_filter(known.astype(float),5)>0.45;floor=np.array([0.36,0.38,0.41])
out=np.zeros((H,W,3));out[:]=np.array([0.08,0.09,0.11]);out[area]=floor
fur=known&dense;out[fur]=(img*shade[...,None])[fur]*0.8+0.2*floor
out[occ]=out[occ]*0.55+np.array([0.95,0.55,0.25])*0.45
st=int(round(1/res))
for j in range(0,W,st):out[:,j]=out[:,j]*0.85+0.15
for i in range(0,H,st):out[i,:]=out[i,:]*0.85+0.15
Image.fromarray((np.clip(np.flipud(out),0,1)*255).astype(np.uint8)).save('office_plan_clean.png')
json.dump({'source':f,'res':res,'origin_uv':lo.tolist(),'width':int(W),'height':int(H),'yaw_align_deg':ROT,
  'levelling':{'p0':p0.tolist(),'R':R.tolist()},'band_m':[0.05,0.45],'scale':'unverified (assumed metres)'},open('office_map.json','w'),indent=1)
print('built',W,H,'rot',ROT)
