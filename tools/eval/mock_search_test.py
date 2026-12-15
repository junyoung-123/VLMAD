"""Mock gateway + mock locate: search rotates until the 3rd heading, then approaches (no robot)."""
import sys,os;sys.path.insert(0,os.path.join(os.path.dirname(__file__),'../../nano_app'))
import object_search as o,visual_approach as va
calls=[];n={'i':0}
class P:
    cancel_generation=0
    def _request(self,step,wait=False):
        calls.append(step);return {'ok':True,'status':'done','scan_fresh':True,'odom_fresh':True,'front_distance_m':2.0}
def fake_locate(t,side=None,after=0.0,post=None):
    n['i']+=1
    return {'bearing_deg':3.0,'box':[400,100,600,800],'count':2,'distance_m':1.5,'distance_source':'lidar','attr_note':'x'} if n['i']>=3 else None
va.locate=fake_locate
va.run=lambda text,goal,p,progress=None,arrive=None,detour=True:(True,['도착(mock)'])
g=o.parse('360도 돌면서 옷 안걸려 있는 의자를 찾아 그 앞으로 가')
found,arr,log,moved=o.run(g,P())
turns=[c for c in calls if c.get('action')=='turn_angle']
assert found and arr and len(turns)==2 and all(t['angle_deg']==45.0 for t in turns),(found,arr,turns)
n['i']=-100
found,arr,log,_=o.run(o.parse('반바퀴 돌면서 가방 찾아'),P())
assert not found and '찾지 못했습니다' in log[-1],log
print('OK',log[-1])
