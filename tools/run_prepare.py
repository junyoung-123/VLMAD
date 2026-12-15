from pathlib import Path
import subprocess
from device import run,NANO
root=Path(__file__).resolve().parents[1]
run('cat > ~/nano_app/prepare_qwen_20261102.py',data=(root/'tools/prepare_qwen.py').read_text())
p=subprocess.Popen(NANO+['python3 -u ~/nano_app/prepare_qwen_20261102.py'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
with (root/'reports/qwen_prepare.log').open('w') as f:
 for line in p.stdout:print(line,end='',flush=True);f.write(line);f.flush()
print('EXIT',p.wait(),flush=True)
