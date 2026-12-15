import sys,json;sys.path.insert(0,'.')
import command_pipeline as cp, visual_approach as va, fusion_navigation as fn, lidar_fusion as lf
sent=[];ST={'front':2.0,'gap':0.30}
def fake(self,step,wait=False):
    a=step['action']
    if a=='status':return {'ok':True,'status':'done','is_docked':False,'scan_fresh':True,'odom_fresh':True,'front_distance_m':ST['front'],'front_gap_m':ST['gap'],'pose_odom':[0,0,0]}
    sent.append(json.dumps({k:v for k,v in step.items() if k!='id'},ensure_ascii=False));return {'ok':True,'status':'done'}
cp.Pipeline._request=fake
va.locate=lambda t,side=None,after=0,**k:{'box':[125,400,210,680],'bearing_deg':2.0,'distance_m':2.0,'distance_source':'camera_ground','count':1,'seconds':1.0}
calls=[]
def fake_fn(text,pipeline,progress=lambda s:None,goal=None,seen=None):
    calls.append((goal,seen and seen['distance_m']));return {'status':'arrived','executed':True,'log':['(mock) Nav2 우회 도착']}
fn.run=fake_fn
lf.sectors=lambda scan=None:{'정면':0.5,'왼쪽 앞':0.4,'왼쪽':0.35,'뒤':1.0,'오른쪽':1.5,'오른쪽 앞':1.2}
p=cp.Pipeline()
for t,gap in [('소화기 앞까지 이동',0.30),('소화기 앞까지 이동',3.0),('옆으로 비켜',0),('장애물 피해서 옆으로 비켜',0),('왼쪽으로 비켜',0),('장애물 피해서 소화기 앞으로 가',0)]:
    sent.clear();calls.clear();ST['gap']=gap
    r=p.handle(t)
    print('###',t,'gap',gap);print('  sent:',sent);print('  nav2:',calls);print('  reply:',r.get('reply','')[:260].replace('\n',' | '))
