from pathlib import Path
from device import run
root=Path(__file__).resolve().parents[1]
print(run('python3 -',data=(root/'tools/pause_cuda_build.py').read_text()))
