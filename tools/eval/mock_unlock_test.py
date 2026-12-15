import sys,json;sys.path.insert(0,'.')
import command_pipeline as cp, chat_logic, lidar_fusion as lf, visual_approach as va
sent=[]
FRONT={'v':2.0}
def fake(self,step,wait=False):
    a=step['action']
    if a=='status':return {'ok':True,'status':'done','is_docked':False,'scan_fresh':True,'odom_fresh':True,'battery_percent':64,'front_distance_m':FRONT['v'],'pose_odom':[0,0,0]}
    if a in('stop','halt'):
        self.cancel_generation=getattr(self,'cancel_generation',0)+1 if a=='stop' else getattr(self,'cancel_generation',0)
        sent.append(a);return {'ok':True,'status':'done'}
    sent.append(json.dumps({k:v for k,v in step.items() if k!='id'},ensure_ascii=False))
    if a=='forward' and len([x for x in sent if '"forward"' in x])>3:return {'ok':False,'status':'blocked','message':'LiDAR 전방 장애물 0.60m'}
    return {'ok':True,'status':'done','message':'ok'}
cp.Pipeline._request=fake
lf.sectors=lambda scan=None:{'정면':2.0,'왼쪽 앞':1.2,'왼쪽':0.4,'뒤':0.3,'오른쪽':1.5,'오른쪽 앞':1.8}
va.locate_presence=lambda t,post=None:t=='chair'
p=cp.Pipeline()
for t in ['앞으로 가지 마','앞으로 가지 말고 뒤로 1초','앞이 비어 있으면 앞으로 2초 가','뒤가 비어 있으면 뒤로 1초 가 아니면 왼쪽으로 90도 돌아','왼쪽에 장애물 있으면 오른쪽으로 45도 돌아',
          '의자가 보이면 앞으로 1초','사람이 보이면 앞으로 1초','배터리 30% 이상이면 앞으로 0.5초','앞으로 5초','1m 가','뒤로 50cm','한 바퀴 돌아','계속 앞으로 가','도킹해','언도킹','사람 피해서 가','앞으로 가면서 왼쪽으로']:
    sent.clear()
    try:r=p.handle(t)
    except Exception as e:r={'reply':'EXC '+repr(e)}
    print('###',t);print('  sent:',sent[:8]);print('  reply:',r.get('reply','').replace('\n',' | ')[:230])
