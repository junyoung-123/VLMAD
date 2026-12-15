from pathlib import Path
from device import run,NANO
import subprocess
root=Path(__file__).resolve().parents[1]
for name,src in [('benchmark_qwen_cuda_20261109.py','benchmark_qwen_cuda.py'),('benchmark_vision_20261102.py','benchmark_vision.py')]:
 run('cat > ~/nano_app/'+name,data=(root/'tools'/src).read_text())
p=subprocess.Popen(NANO+['PYTHONDONTWRITEBYTECODE=1 python3 -u ~/nano_app/benchmark_qwen_cuda_20261109.py'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
with (root/'reports/qwen_cuda_benchmark.log').open('w') as f:
 for line in p.stdout:print(line,end='',flush=True);f.write(line);f.flush()
print('EXIT',p.wait(),flush=True)
(root/'reports/qwen_cuda_benchmark.json').write_text(run('cat ~/nano_app/data/qwen_cuda_benchmark_20261109.json'))
