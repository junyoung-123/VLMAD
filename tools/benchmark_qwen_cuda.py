"""Nano-only read-only intent comparison (CUDA full offload, 2026-11-09); no robot transport imports."""
import json,time,subprocess,statistics
from pathlib import Path
import requests
APP=Path.home()/'nano_app';OUT=APP/'data/qwen_cuda_benchmark_20261109.json'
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

restore=[u for u in ['nano-stack-guardian.service','nano-vlm.service'] if subprocess.run(['systemctl','--user','is-active','--quiet',u]).returncode==0]
worker_active=subprocess.run(['systemctl','--user','is-active','--quiet','nano-semantic-vfm.service']).returncode==0
try:
 binary=APP/'runtime/llama_qwen3/build/bin/llama-server'
 deadline=time.monotonic()+900
 while not binary.exists():
  if time.monotonic()>deadline:raise RuntimeError('CUDA runtime build not complete')
  time.sleep(2)
 helptext=subprocess.run([str(binary),'--help'],capture_output=True,text=True,timeout=10).stdout
 subprocess.run(['systemctl','--user','stop','nano-stack-guardian.service','nano-vlm.service'],check=True)
 models=APP/'models/qwen3_vl_2b'
 command=['systemd-run','--user','--unit=nano-qwen-cuda-benchmark','--collect','--property=RuntimeMaxSec=900','--property=MemoryHigh=2400M','--property=MemoryMax=4G','--property=MemorySwapMax=1G','--property=CPUQuota=300%','--property=ExecStopPost=/usr/bin/systemctl --user start nano-vlm.service nano-stack-guardian.service',str(binary),'-m',str(models/'Qwen3VL-2B-Instruct-Q4_K_M.gguf'),'--mmproj',str(models/'mmproj-Qwen3VL-2B-Instruct-Q8_0.gguf'),'--host','127.0.0.1','--port','8089','-c','2048','-np','1','-t','3','-b','128','-ub','64','-ngl','99']
 if '--image-max-tokens' in helptext:command+=['--image-max-tokens','256']
 subprocess.run(command,check=True)
 end=time.monotonic()+120
 while time.monotonic()<end:
  try:
   if requests.get('http://127.0.0.1:8089/health',timeout=2).status_code==200:break
  except requests.RequestException:pass
  if subprocess.run(['systemctl','--user','is-active','--quiet','nano-qwen-cuda-benchmark']).returncode:raise RuntimeError('Candidate stopped during loading')
  time.sleep(1)
 else:raise RuntimeError('Candidate loading timeout')
 check('qwen3_vl_2b_q4_cuda',8089)
 print('TEXT_MEMORY',subprocess.run(['systemctl','--user','show','nano-qwen-cuda-benchmark','-p','MemoryCurrent','-p','MemoryPeak'],capture_output=True,text=True).stdout,flush=True)
 # Exercise the actual command planner with the candidate; never call handle or transport.
 import os
 os.environ['NANO_VLM_URL']='http://127.0.0.1:8089/v1/chat/completions'
 os.environ['NANO_VLM_MODEL_NAME']='Qwen3-VL-2B'
 os.environ['NANO_VLM_STRUCTURED']='1'
 from command_pipeline import Pipeline
 planner_rows=[]
 for text in ['앞으로 1초 천천히 가','뒤로 0.5초 천천히 가','오른쪽으로 45도 회전해']:
  t=time.monotonic();steps,origin=Pipeline().plan(text)
  row={'text':text,'steps':steps,'origin':origin,'seconds':round(time.monotonic()-t,2),'executed':False}
  planner_rows.append(row);print('PIPELINE_PLAN_ONLY',json.dumps(row,ensure_ascii=False),flush=True)
 results['pipeline_plan_only']=planner_rows;save()
 results['meminfo_with_vfm']=subprocess.run(['free','-m'],capture_output=True,text=True).stdout;save();print('FREE_WITH_VFM',results['meminfo_with_vfm'],flush=True)
 if worker_active:subprocess.run(['systemctl','--user','stop','nano-semantic-vfm.service'],check=True)
 from benchmark_vision_20261102 import check as vision_check
 results['vision']=vision_check(8089,'qwen2b_cuda');save()
 print('VISION_MEMORY',subprocess.run(['systemctl','--user','show','nano-qwen-cuda-benchmark','-p','MemoryCurrent','-p','MemoryPeak'],capture_output=True,text=True).stdout,flush=True)
except Exception as e:
 results['error']=str(e);save();print('CANDIDATE_ERROR',repr(e),flush=True)
finally:
 subprocess.run(['systemctl','--user','stop','nano-qwen-cuda-benchmark.service'])
 if restore:subprocess.run(['systemctl','--user','start',*restore],check=True)
 if worker_active:subprocess.run(['systemctl','--user','start','nano-semantic-vfm.service'],check=True)
 print('PRODUCTION_SERVICES_RESTORED',flush=True)
