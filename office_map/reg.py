import numpy as np,math,sys
from PIL import Image
ml=type(sys)('ml');src=open('map_localizer.py').read().replace("HERE=Path(__file__).resolve().parent","HERE=Path('/home/hwang/Desktop/vfm_실험/nano_stack_20261102/nano_app')")
exec(compile(src,'ml','exec'),ml.__dict__)
im=np.asarray(Image.open('lidar/office_lidar_20261112.pgm'));H=im.shape[0];res=0.05;org=(-7.47,-11.4)
i,j=np.nonzero(im<50);x=org[0]+j*res;y=org[1]+(H-1-i)*res;pts=ml.thin(np.c_[x,y],0.08)
