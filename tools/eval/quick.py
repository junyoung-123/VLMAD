import os,sys,shutil,tempfile,time
os.environ.setdefault('NANO_VLM_MODEL_NAME','Qwen3-VL-2B');sys.path.insert(0,os.path.expanduser('~/nano_app'))
from pathlib import Path
import visual_approach as va, vision_qa as vq
EV=Path('/tmp/eval')
def scene(n):
    d=Path(tempfile.mkdtemp());shutil.copy(EV/(n+'.jpg'),d/'camera_latest.jpg');os.utime(d/'camera_latest.jpg');return d
for sc,t in [('empty','box'),('empty','table'),('empty','chair'),('empty','cabinet'),('chairs','chair'),('chairs','desk'),('chairs','box'),('chairs','black jacket'),('chairs','trash can')]:
    va.DATA=scene(sc);r=va.locate(t);print('G',sc,t,'=>',None if r is None else (r['bearing_deg'],r['box']),flush=True)
for sc,q in [('chairs','의자 있어?'),('chairs','의자는 무슨 색이야?'),('chairs','뭐가 보여?'),('empty','뭐가 보여?')]:
    print('Q',sc,q,'=>',vq.answer(q,data=scene(sc))['answer'][:150].replace('\n',' '),flush=True)
