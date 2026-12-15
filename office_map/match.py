import json,base64,numpy as np,time,sys
from scipy.signal import fftconvolve
def load_scan(fn):
    rec=json.load(open(fn))
    r=np.frombuffer(base64.b64decode(rec['ranges_f32_b64']),np.float32).astype(float)
    a=rec['angle_min']+np.arange(len(r))*rec['angle_increment']
    ok=np.isfinite(r)&(r>=0.15)&(r<=10);a=a[ok]+np.pi/2;r=r[ok]
    return np.c_[r*np.cos(a)-0.04,r*np.sin(a)]
def search(pts,L,cres,org,ks,ths):
    out=[]
    for k in ks:
      for th in ths:
        c,s=np.cos(th),np.sin(th);q=(pts@np.array([[c,s],[-s,c]]))*k
        qi=np.round(q/cres).astype(int);mn=qi.min(0);mx=qi.max(0)
        K=np.zeros((mx[1]-mn[1]+1,mx[0]-mn[0]+1));np.add.at(K,(qi[:,1]-mn[1],qi[:,0]-mn[0]),1)
        S=fftconvolve(L,K[::-1,::-1],mode='full')
        i,j=np.unravel_index(np.argmax(S),S.shape)
        oi,oj=i-(K.shape[0]-1),j-(K.shape[1]-1)
        out.append((S[i,j]/len(pts),k,np.degrees(th)%360,(oj-mn[0])*cres+org[0],(oi-mn[1])*cres+org[1]))
    return sorted(out,reverse=True)
if __name__=='__main__':
    pts=load_scan(sys.argv[1] if len(sys.argv)>1 else 'scan_now.json')
    z=np.load('office_map.npz');lik=z['lik'];res=float(z['res']);org=z['origin']
    t0=time.time()
    b=search(pts,lik[::2,::2],res*2,org,np.arange(0.80,1.21,0.04),np.radians(np.arange(0,360,2)))
    print('coarse',round(time.time()-t0,1),'s');[print(np.round(x,3)) for x in b[:10]]
    k0,th0=b[0][1],b[0][2]
    f=search(pts,lik,res,org,np.arange(k0-0.04,k0+0.041,0.01),np.radians(np.arange(th0-3,th0+3.1,0.5)))
    print('fine');[print(np.round(x,3)) for x in f[:5]]
    np.save('match_best.npy',np.array(f[0]))
