from pathlib import Path
from device import run
print(run('python3 -',data=Path(__file__).with_name('stop_optional_cuda_build.py').read_text()))
