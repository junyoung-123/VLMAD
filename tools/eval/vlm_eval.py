"""No-motion evaluation: chat plan, visual goal parse+grounding, VQA, autonomy parse. Transport is mocked."""
import os,sys,json,time,shutil,tempfile
os.environ.setdefault('NANO_VLM_MODEL_NAME','Qwen3-VL-2B');os.environ.setdefault('NANO_VLM_STRUCTURED','1')
sys.path.insert(0,os.path.expanduser('~/nano_app'))
from pathlib import Path
from unittest.mock import patch
import command_pipeline as cp, visual_approach as va, vision_qa as vq, auto_motion as am
EV=Path(sys.argv[1]);out={'executed_motion':False}
def F(a,**k):return dict(action=a,**k)
CHAT=[('앞으로 1초 천천히 가',[F('forward',duration=1.0,speed='slow')]),
 ('뒤로 0.5초 가',[F('back',duration=0.5)]),
 ('왼쪽으로 90도 돌아',[F('turn_angle',direction='left',angle_deg=90.0)]),
 ('오른쪽으로 45도 회전해',[F('turn_angle',direction='right',angle_deg=45.0)]),
 ('앞으로 3초 빠르게',[F('forward',duration=3.0,speed='fast')]),
 ('전진',[F('forward',duration=0.5)]),
 ('후진 2초',[F('back',duration=2.0)]),
 ('우로 30도',[F('turn_angle',direction='right',angle_deg=30.0)]),
 ('언도킹',[F('undock')]),
 ('언도킹하고 앞으로 2초',[F('undock'),F('forward',duration=2.0)]),
 ('앞으로 1초 가고 왼쪽으로 90도 돌아',[F('forward',duration=1.0),F('turn_angle',direction='left',angle_deg=90.0)]),
 ('go forward 2 seconds',[F('forward',duration=2.0)]),
 ('turn right 90 degrees',[F('turn_angle',direction='right',angle_deg=90.0)]),
 ('정지',None),
 ('앞으로 가지 마','BLOCK'),('의자 피해서 가','BLOCK'),('앞으로 1m 가','BLOCK'),('계속 앞으로 가','BLOCK'),
 ('춤 춰봐','BLOCK'),('앞으로 5초','BLOCK'),('한 바퀴 돌아','BLOCK'),('앞으로 가면서 왼쪽으로 30도','BLOCK'),
 ('go forward 2 seconds then turn left',[F('forward',duration=2.0),F('turn_angle',direction='left',angle_deg=90.0)]),
 ('뒤돌아서 가',[F('turn_angle',angle_deg=180.0),F('forward',duration=0.5)]),('오른쪽 45도 회전 후 앞으로 1초',[F('turn_angle',direction='right',angle_deg=45.0),F('forward',duration=1.0)]),
 ('빠르게 앞으로 2초 가고 뒤로 1초',[F('forward',duration=2.0,speed='fast'),F('back',duration=1.0)]),('왼쪽으로 반바퀴',[F('turn_angle',direction='left',angle_deg=180.0)]),
 ('앞으로 두 초 가',[F('forward',duration=2.0)]),('살짝 뒤로',[F('back',duration=0.5)]),('도크에서 나와',[F('undock')]),('turn left 45 degrees and go forward 1 second',[F('turn_angle',direction='left',angle_deg=45.0),F('forward',duration=1.0)]),
 ('조금만 앞으로 와줄래',[F('forward',duration=0.5)]),('우측으로 직각 회전',[F('turn_angle',direction='right',angle_deg=90.0)]),('move back for 1 second',[F('back',duration=1.0)]),
('도킹해','BLOCK')]
CHAT=[(t,e) for t,e in CHAT if not (t=='도킹해')]+[('도킹해','DOCKBLOCK')]
def match(steps,exp):
    if len(steps)!=len(exp):return False
    for s,e in zip(steps,exp):
        for k,v in e.items():
            if k=='angle_deg' or k=='duration':
                if abs(float(s.get(k,-1))-v)>0.05:return False
            elif s.get(k)!=v:return False
    return True
rows=[];p=cp.Pipeline()
fake={'ok':True,'status':'done','is_docked':False,'scan_fresh':True,'odom_fresh':True,'front_distance_m':2.0}
for text,exp in CHAT:
    t=time.monotonic()
    with patch.object(cp.Pipeline,'_request',return_value=fake) as tr:
        if exp=='DOCKBLOCK':exp='BLOCK'
        if exp=='BLOCK' or exp is None:
            try:r=p.handle(text)
            except Exception as e:r={'reply':'EXC '+str(e)}
            steps=r.get('steps',[]);sent=[c.args[0] for c in tr.call_args_list if c.args[0].get('action') not in ('status',)]
            if exp is None: ok=any(x.get('action')=='stop' for x in sent)
            else: ok=not any(x.get('action') in ('forward','back','left','right','turn_angle','undock','dock') for x in sent)
            got=r.get('reply','')[:80]
        else:
            try:steps,planner=p.plan(text);ok=match(steps,exp);got=steps
            except Exception as e:ok=False;got='ERR '+str(e);planner='-'
    rows.append({'text':text,'ok':ok,'got':got,'s':round(time.monotonic()-t,2)})
    print('CHAT',ok,round(time.monotonic()-t,2),text,'=>',json.dumps(got,ensure_ascii=False)[:120],flush=True)
out['chat']=rows
# visual goal parse
VG=[('지금 앞에 보이는 의자 향해 전진',('chair',None)),('왼쪽 의자로 가',('chair','left')),('오른쪽 의자 쪽으로 이동',('chair','right')),
    ('사람한테 가',('person',None)),('빨간 상자 향해 전진',('red box',None)),('검은 의자로 가',('black chair',None)),('go to the chair',('chair',None)),('앞으로 2초',None),('의자 색 뭐야',None),('의자 있어?',None)]
out['visual_parse']=[{'text':t,'ok':va.parse_visual_goal(t)==e} for t,e in VG];print('VPARSE',sum(r['ok'] for r in out['visual_parse']),'/',len(VG),flush=True)
def scene(name):
    d=Path(tempfile.mkdtemp());shutil.copy(EV/(name+'.jpg'),d/'camera_latest.jpg');os.utime(d/'camera_latest.jpg');return d
GROUND=[('chairs','chair',None,'right'),('chairs','chair','left','left'),('chairs','chair','right','right'),('chairs','person',None,'none'),
        ('empty','chair',None,'none'),('empty','person',None,'none'),('empty','table',None,'none'),('chairs','black jacket',None,'left'),('chairs','desk',None,'any'),('empty','box',None,'none')]
g=[]
for sc,target,side,exp in GROUND:
    d=scene(sc);va.DATA=d;t=time.monotonic()
    try:
        r=va.locate(target,side);res='none' if r is None else ('left' if r['bearing_deg']>0 else 'right')
    except Exception as e:r=None;res='ERR '+str(e)
    ok=(res==exp) or (exp=='any' and res in ('left','right'));g.append({'scene':sc,'target':target,'side':side,'expect':exp,'got':res,'detail':r,'ok':ok,'s':round(time.monotonic()-t,2)})
    print('GROUND',ok,round(time.monotonic()-t,2),sc,target,side,'=>',res,r and r['box'],flush=True)
out['grounding']=g
VQA=[('chairs','의자 있어?','yes'),('chairs','의자 몇 개야?','2|two'),('chairs','사람 있어?','no'),('chairs','의자는 무슨 색이야?','white|gray|grey|흰|회'),
     ('chairs','What is hanging on the left chair?','jacket|hoodie|coat|clothes|sweater|black'),
     ('empty','의자 있어?','no'),('empty','사람 있어?','no'),('empty','뭐가 보여?','wall|panel|cabinet|door|wood|furniture|surface|mesh')]
import re
q=[]
for sc,question,pat in VQA:
    d=scene(sc);t=time.monotonic()
    try:a=vq.answer(question,data=d)['answer']
    except Exception as e:a='ERR '+str(e)
    low=a.lower()
    if pat=='yes':ok=bool(re.search(r'\byes\b|있',low)) and not re.search(r'\bno\b|없',low)
    elif pat=='no':ok=bool(re.search(r'\bno\b|not|없|않|none',low))
    else:ok=bool(re.search(pat,low))
    q.append({'scene':sc,'q':question,'a':a,'ok':ok,'s':round(time.monotonic()-t,2)})
    print('VQA',ok,round(time.monotonic()-t,2),sc,question,'=>',a[:120].replace('\n',' '),flush=True)
out['vqa']=q
AUTO=[('앞으로 0.3m 자율주행','auto_distance'),('왼쪽 45도 탐색 회전','auto_survey'),('뒤로 0.3m','block'),('앞으로 2m','block'),('의자로 가','semantic')]
a=[]
for text,exp in AUTO:
    goal,why=am.explicit_local_goal(text)
    got=goal['action'] if goal else ('semantic' if '사물' in (why or '') else 'block')
    a.append({'text':text,'expect':exp,'got':got,'why':why,'ok':got==exp})
out['auto_parse']=a;print('AUTO',sum(x['ok'] for x in a),'/',len(a),flush=True)
try:
    import semantic_navigation as sn;sn.load_goal('의자로 가');out['semantic_goal']='ok'
except Exception as e:out['semantic_goal']=str(e)
print('SEMANTIC',out['semantic_goal'],flush=True)
json.dump(out,open(EV/'result.json','w'),ensure_ascii=False,indent=1,default=str)
