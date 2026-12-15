from pathlib import Path
import shlex,time,json
from device import run
root=Path(__file__).resolve().parents[1]
changed=['command_pipeline.py','vision_qa.py','turtlebot_display.py','nano_stack_guardian.py','inference_budget.py','vlm_protocol.py','local_vlm_planner.py']
for name in changed:
 text=(root/'nano_app'/name).read_text();compile(text,name,'exec')
 run('test ! -f ~/nano_app/'+name+' || cp -an ~/nano_app/'+name+' ~/nano_app/'+name+'.before_qwen_local_20261102')
 run('cat > ~/nano_app/'+name,data=text)
for p in (root/'tests').glob('test_*.py'):
 text=p.read_text().replace("Path(__file__).resolve().parents[1]/'nano_app'","Path(__file__).resolve().parents[1]")
 run('cat > ~/nano_app/tests/'+p.name,data=text)
print(run('cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -p "test_*.py" && PYTHONDONTWRITEBYTECODE=1 python3 -m unittest test_chat_intent_20261015 test_nano_guardian_identity_20261016 2>&1'),flush=True)
(root/'reports/previous_model_service.txt').write_text(run('systemctl --user cat nano-vlm nano-display'))
run('mkdir -p ~/.config/systemd/user/nano-vlm.service.d ~/.config/systemd/user/nano-display.service.d')
profile='''[Service]
ExecStart=
ExecStart=/home/sequororin/nano_app/runtime/llama_qwen3/build_cpu/bin/llama-server -m /home/sequororin/nano_app/models/qwen3_vl_2b/Qwen3VL-2B-Instruct-Q4_K_M.gguf --mmproj /home/sequororin/nano_app/models/qwen3_vl_2b/mmproj-Qwen3VL-2B-Instruct-Q8_0.gguf --host 127.0.0.1 --port 8088 -c 2048 -np 1 -t 3 -b 128 -ub 64 -ngl 0 --no-mmproj-offload --image-max-tokens 256
MemoryHigh=2600M
MemoryMax=3500M
MemorySwapMax=1G
CPUQuota=300%
'''
run('cat > ~/.config/systemd/user/nano-vlm.service.d/40-local-qwen.conf',data=profile)
run('cat > ~/.config/systemd/user/nano-display.service.d/40-local-model.conf',data='''[Service]
Environment=NANO_VLM_MODEL_NAME=Qwen3-VL-2B
Environment=NANO_VLM_URL=http://127.0.0.1:8088/v1/chat/completions
Environment=NANO_VLM_STRUCTURED=1
''')
print(run('systemctl --user daemon-reload; systemctl --user restart nano-vlm; systemctl --user restart nano-stack-guardian'),flush=True)
probe='''import requests,time
end=time.monotonic()+90
while time.monotonic()<end:
 try:
  r=requests.get("http://127.0.0.1:8088/health",timeout=2)
  if r.status_code==200:
   print("QWEN_HEALTH",r.json());print(requests.get("http://127.0.0.1:8088/v1/models",timeout=3).json());break
 except requests.RequestException:pass
 time.sleep(1)
else:raise RuntimeError("Qwen startup failed")
'''
try:print(run('python3 -',data=probe,timeout=100),flush=True)
except Exception:
 print(run('mv ~/.config/systemd/user/nano-vlm.service.d/40-local-qwen.conf ~/.config/systemd/user/nano-vlm.service.d/40-local-qwen.failed; mv ~/.config/systemd/user/nano-display.service.d/40-local-model.conf ~/.config/systemd/user/nano-display.service.d/40-local-model.failed; systemctl --user daemon-reload; systemctl --user restart nano-vlm nano-display'),flush=True)
 raise
print(run('systemctl --user restart nano-display; systemctl --user is-active nano-vlm nano-display nano-live nano-semantic-vfm nano-stack-guardian sequor-capture-autoboot'),flush=True)
print('NANO_LOCAL_QWEN_DEPLOYED',flush=True)
