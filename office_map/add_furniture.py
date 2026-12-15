"""Add PLY furniture (anything 0.05-0.80 m above the floor, metric) to the planning map (2026-11-12)."""
import json,numpy as np
from scipy import ndimage
f='/home/hwang/Downloads/orange_office_sfm_3DGS.ply'
raw=open(f,'rb').read(20000);h0=raw.index(b'end_header\n')+11
props=[l.split()[-1].decode() for l in raw[:h0].split(b'\n') if l.startswith(b'property')]
d=np.memmap(f,dtype='<f4',mode='r',offset=h0,shape=(1460427,len(props)));P={p:i for i,p in enumerate(props)}
xyz=np.array(d[:,[P['x'],P['y'],P['z']]],float);op=1/(1+np.exp(-np.array(d[:,P['opacity']])))
sc=np.exp(np.array(d[:,[P['scale_0'],P['scale_1'],P['scale_2']]])).max(1)
m=(op>0.35)&(sc<np.percentile(sc,97));xyz,op=xyz[m],op[m]
meta=json.load(open('office_map.json'));L=meta['levelling'];R=np.array(L['R']);p0=np.array(L['p0'])
u,v,h=((xyz-p0)@R.T).T
z=dict(np.load('office_map_loc.npz'));res=float(z['res']);org=z['origin'];Hh,W=z['occ'].shape;k=float(z['k_fixed'])
def grid(band):
    g=np.zeros((Hh,W));i=((v[band]-org[1])/res).astype(int);j=((u[band]-org[0])/res).astype(int)
    ok=(i>=0)&(i<Hh)&(j>=0)&(j<W);np.add.at(g,(i[ok],j[ok]),op[band][ok]);return g
low=grid((h>0.05*k)&(h<0.40*k));top=grid((h>=0.40*k)&(h<0.80*k))   # legs/panels vs desk tops (sparser)
fur=(low>=1.5)|(top>=0.6)
fur=ndimage.binary_opening(fur,iterations=1)            # drop single-cell noise
fur=ndimage.binary_fill_holes(ndimage.binary_closing(fur,iterations=7))   # solidify desk tops / panels, fill enclosed desk interiors
lab,n=ndimage.label(fur);sz=np.bincount(lab.ravel());fur&=(sz>=40)[lab]   # keep real furniture blobs (>=0.025 m^2 PLY)
z['occ_furniture']=fur;np.savez_compressed('office_map_loc.npz',**z)
print('furniture cells',fur.sum(),'frac',round(fur.mean(),3))
from PIL import Image
img=np.full((Hh,W,3),230,np.uint8);img[~z['area']]=[120,120,120];img[fur]=[200,120,40];img[z['occ']]=[0,0,0]
Image.fromarray(np.flipud(img)).resize((W*2,Hh*2)).save('/tmp/claude-1000/-home-hwang/5c7b455f-dda9-453e-af8c-4851e308c58e/scratchpad/furniture.png')
