from pathlib import Path
from device import run,NANO
import subprocess
root=Path(__file__).resolve().parents[1]
script='''import os,time,json,requests
from pathlib import Path
os.environ['NANO_VLM_MODEL_NAME']='Qwen3-VL-2B'
os.environ['NANO_VLM_STRUCTURED']='1'
from command_pipeline import Pipeline
results={'checked_at':time.time(),'inference_host':os.uname().nodename,'architecture':os.uname().machine,'executed_motion':False}
p=Pipeline();rows=[]
for text in ['앞으로 1초 천천히 가','뒤로 0.5초 천천히 가','오른쪽으로 45도 회전해']:
 t=time.monotonic();steps,origin=p.plan(text)
 row={'text':text,'steps':steps,'planner':origin,'seconds':round(time.monotonic()-t,2),'executed':False}
 rows.append(row);print('ACTUAL_PLANNER',json.dumps(row,ensure_ascii=False),flush=True)
results['plans']=rows
# Even a transport spy must see no request for a prohibited negative command.
from unittest.mock import patch
with patch.object(p,'_request') as transport:
 blocked=p.handle('앞으로 가지 마')
 assert not blocked['executed'] and not transport.called
results['negative_command']=blocked
from vision_qa import answer
results['vqa']=answer('사진에 의자가 보이나요? 검은 선은 어디에 있나요?')
print('ACTUAL_VQA',json.dumps(results['vqa'],ensure_ascii=False),flush=True)
from inference_budget import LEASE
assert not LEASE.exists(),'Image inference lease did not clean up'
end=time.monotonic()+60
while time.monotonic()<end:
 status_path=Path.home()/'nano_app/data/semantic_vfm_status.json'
 try:
  status=json.loads(status_path.read_text())
  if status.get('state')=='live' and time.time()-status_path.stat().st_mtime<10:
   results['vfm_after_vision']=status;break
 except (OSError,ValueError):pass
 time.sleep(2)
else:raise RuntimeError('VFM did not resume after image inference')
results['model_api']=requests.get('http://127.0.0.1:8088/v1/models',timeout=3).json()
results['robot_read_only']=p._request({'action':'status'},False)
(Path.home()/'nano_app/data/local_stack_verification_20261102.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
print('VFM_RESUMED',results['vfm_after_vision']['infer_s'],flush=True)
print('READ_ONLY_STATUS',json.dumps(results['robot_read_only'],ensure_ascii=False),flush=True)
'''
command='cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 python3 -u -'
p=subprocess.Popen(NANO+[command],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
p.stdin.write(script);p.stdin.close()
with (root/'reports/local_stack_verification.log').open('w') as f:
 for line in p.stdout:print(line,end='',flush=True);f.write(line);f.flush()
code=p.wait();print('EXIT',code,flush=True)
if code:raise RuntimeError('Local stack verification failed')
(root/'reports/local_stack_verification.json').write_text(run('cat ~/nano_app/data/local_stack_verification_20261102.json'))
print(run('systemctl --user is-active nano-vlm nano-display nano-live nano-semantic-vfm nano-stack-guardian sequor-capture-autoboot; free -h; cat ~/nano_app/data/live_status.txt'),flush=True)
