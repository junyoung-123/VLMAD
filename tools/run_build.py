from pathlib import Path
import subprocess
from device import run,NANO
root=Path(__file__).resolve().parents[1]
run('cat > ~/nano_app/build_qwen_runtime_20261102.py',data=(root/'tools/build_qwen_runtime.py').read_text())
p=subprocess.Popen(NANO+['nice -n 10 python3 -u ~/nano_app/build_qwen_runtime_20261102.py'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
with (root/'reports/qwen_build.log').open('w') as f:
 for line in p.stdout:
  f.write(line);f.flush()
  if any(s in line for s in ('%]','Error','error:','BUILD_COMPLETE','CMake Error')):print(line,end='',flush=True)
print('EXIT',p.wait(),flush=True)
