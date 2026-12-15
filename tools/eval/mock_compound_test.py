import sys,json;sys.path.insert(0,'.')
import command_pipeline as cp, chat_logic, lidar_fusion as lf, visual_approach as va
sent=[];ST={'front':1.6}
def fake(self,step,wait=False):
    a=step['action']
    if a=='status':return {'ok':True,'status':'done','is_docked':False,'scan_fresh':True,'odom_fresh':True,'battery_percent':64,'front_distance_m':ST['front'],'pose_odom':[0,0,0]}
    if a in('stop','halt'):sent.append(a);return {'ok':True,'status':'done'}
    sent.append(json.dumps({k:v for k,v in step.items() if k!='id'},ensure_ascii=False))
    if a=='move_distance':ST['front']-=step['distance_m']
    return {'ok':True,'status':'done','message':'ok'}
cp.Pipeline._request=fake
seen_side=[]
def loc(target,side=None,after=0,**k):
    seen_side.append((target,side));return {'box':[400,300,600,700],'bearing_deg':3.0,'distance_m':ST['front'],'count':1,'seconds':1.0}
va.locate=loc;va._translate=lambda n:{'받침대':'stand'}.get(n,n)
p=cp.Pipeline()
for t in ['지금 앞에 보이는 받침대 까지 가서 오른쪽으로 180도 회전','받침대까지 가서 180도 회전','의자까지 가서 왼쪽으로 90도 돌아','의자 향해 전진','2m 가','앞으로 2초 가고 왼쪽으로 90도']:
    sent.clear();seen_side.clear();ST['front']=1.6
    try:r=p.handle(t)
    except Exception as e:r={'reply':'EXC '+repr(e)}
    print('###',t);print('  locate:',seen_side);print('  sent:',sent);print('  reply:',r.get('reply','').replace('\n',' | ')[:300])
