from pathlib import Path
import subprocess,shlex
from device import run,NANO
root=Path(__file__).resolve().parents[1]
run('cat > ~/nano_app/benchmark_local_vlm_20261102.py',data=(root/'tools/benchmark_local_vlm.py').read_text())
p=subprocess.Popen(NANO+['PYTHONDONTWRITEBYTECODE=1 python3 -u ~/nano_app/benchmark_local_vlm_20261102.py'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
with (root/'reports/model_benchmark.log').open('w') as f:
 for line in p.stdout:print(line,end='',flush=True);f.write(line);f.flush()
print('EXIT',p.wait(),flush=True)
(root/'reports/model_benchmark.json').write_text(run('cat ~/nano_app/data/model_benchmark_20261102.json'))
