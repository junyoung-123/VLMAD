from pathlib import Path
from device import run
import hashlib
root=Path(__file__).resolve().parents[1]
for name in ['command_pipeline.py','vision_qa.py','nano_live_receiver.py']:
    previous=(root/'archive'/(name+'.original')).read_text()
    current=run('cat ~/nano_app/'+name)
    if current!=previous:raise RuntimeError(name+' changed remotely; refusing to overwrite')
for name in ['command_pipeline.py','vision_qa.py','nano_live_receiver.py','vlm_protocol.py']:
    source=(root/'nano_app'/name).read_text();compile(source,name,'exec')
    run(f'test ! -f ~/nano_app/{name} || cp -an ~/nano_app/{name} ~/nano_app/{name}.before_nano_local_20261102')
    run('cat > ~/nano_app/'+name,data=source)
run('mkdir -p ~/nano_app/tests')
run('cat > ~/nano_app/tests/test_local_control.py',data=(root/'tests/test_local_control.py').read_text().replace("Path(__file__).resolve().parents[1]/'nano_app'","Path(__file__).resolve().parents[1]"))
print(run('cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 python3 tests/test_local_control.py && PYTHONDONTWRITEBYTECODE=1 python3 -m unittest test_chat_intent_20261015 test_nano_guardian_identity_20261016 2>&1'))
print(run('systemctl --user restart nano-live nano-display; systemctl --user is-active nano-live nano-display sequor-capture-autoboot'))
print('SAFE_CHANGES_DEPLOYED',flush=True)
