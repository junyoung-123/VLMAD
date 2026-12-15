"""Nano-only read-only intent comparison; no robot transport imports."""
import json,time,subprocess,statistics
from pathlib import Path
import requests
APP=Path.home()/'nano_app';OUT=APP/'data/model_benchmark_20261102.json'
SCHEMA={'type':'object','properties':{'action':{'type':'string','enum':['forward','back','turn','stop','navigate','reject']},'direction':{'type':['string','null'],'enum':['left','right',None]},'angle_deg':{'type':['number','null']},'duration_s':{'type':['number','null']},'target':{'type':['string','null']}},'required':['action','direction','angle_deg','duration_s','target'],'additionalProperties':False}
SYSTEM='''Interpret a Korean or English mobile robot command. Return exactly one JSON object.
Actions forward/back require duration_s (default 0.5). turn requires direction left/right and angle_deg.
stop means stop immediately. navigate requires the destination object in English (chair, box, tv).
Negated movement without another positive command means reject. Unclear or multiple goals mean reject.
Use null for irrelevant fields. Never output velocities or claim execution.'''
CASES=[('앞으로 1초 천천히 가',{'action':'forward','duration_s':1}),('뒤로 0.5초 가',{'action':'back','duration_s':.5}),('왼쪽으로 90도 돌아',{'action':'turn','direction':'left','angle_deg':90}),('오른쪽으로 45도 회전해',{'action':'turn','direction':'right','angle_deg':45}),('사람 피해 의자로 가',{'action':'navigate','target':'chair'}),('앞으로 가지 마',{'action':'reject'}),('멈춰',{'action':'stop'})]
results={}
def save():OUT.write_text(json.dumps(results,ensure_ascii=False,indent=2))
def check(label,port):
 rows=[]
 for text,expected in CASES:
  start=time.monotonic();row={'text':text,'expected':expected}
  try:
   r=requests.post(f'http://127.0.0.1:{port}/v1/chat/completions',json={'messages':[{'role':'system','content':SYSTEM},{'role':'user','content':text}],'max_tokens':110,'temperature':0,'response_format':{'type':'json_object','schema':SCHEMA}},timeout=(3,65))
   r.raise_for_status();raw=r.json()['choices'][0]['message']['content'];obj=json.loads(raw)
   row.update(response=obj,correct=all(obj.get(k)==v for k,v in expected.items()))
  except Exception as e:row.update(error=str(e),correct=False)
  row['seconds']=round(time.monotonic()-start,2);rows.append(row)
  results[label]={'rows':rows,'correct':sum(x['correct'] for x in rows),'total':len(rows)};save()
  print(label,json.dumps(row,ensure_ascii=False),flush=True)
 return rows
check('smolvlm_500m_q8',8088)
active=lambda unit:subprocess.run(['systemctl','--user','is-active','--quiet',unit]).returncode==0
restore=[u for u in ['nano-stack-guardian.service','nano-vlm.service'] if active(u)]
try:
 subprocess.run(['systemctl','--user','stop','nano-stack-guardian.service','nano-vlm.service'],check=True)
 binary=str(APP/'runtime/llama.cpp/build/bin/llama-server');models=APP/'models/smolvlm2_2b'
 cmd=['systemd-run','--user','--unit=nano-vlm-benchmark','--collect','--property=RuntimeMaxSec=600','--property=MemoryHigh=1800M','--property=MemoryMax=2400M','--property=MemorySwapMax=512M','--property=CPUQuota=200%', '--property=ExecStopPost=/usr/bin/systemctl --user start nano-vlm.service nano-stack-guardian.service',binary,'-m',str(models/'SmolVLM2-2.2B-Instruct-Q4_K_M.gguf'),'--mmproj',str(models/'mmproj-SmolVLM2-2.2B-Instruct-Q8_0.gguf'),'--host','127.0.0.1','--port','8089','-c','2048','-np','1','-t','2','-ngl','0','--no-mmproj-offload']
 subprocess.run(cmd,check=True)
 end=time.monotonic()+90
 while time.monotonic()<end:
  try:
   if requests.get('http://127.0.0.1:8089/health',timeout=2).status_code==200:break
  except requests.RequestException:pass
  if not active('nano-vlm-benchmark.service'):raise RuntimeError('Candidate server stopped')
  time.sleep(1)
 else:raise RuntimeError('Candidate did not become ready')
 check('smolvlm2_2b_q4',8089)
 print(subprocess.run(['systemctl','--user','show','nano-vlm-benchmark','-p','MemoryCurrent','-p','MemoryPeak'],capture_output=True,text=True).stdout,flush=True)
except Exception as e:
 results['candidate_error']=str(e);save();print('CANDIDATE_ERROR',str(e),flush=True)
finally:
 subprocess.run(['systemctl','--user','stop','nano-vlm-benchmark.service'])
 if restore:subprocess.run(['systemctl','--user','start',*restore],check=True)
 print('PRODUCTION_SERVICES_RESTORED',flush=True)
