from pathlib import Path
from device import run,NANO
import subprocess
root=Path(__file__).resolve().parents[1]
run('cat > ~/nano_app/benchmark_vision_20261102.py',data=(root/'tools/benchmark_vision.py').read_text())
subprocess.run(NANO+['cat > ~/nano_app/data/model_comparison_rgb.jpg'],input=(root/'reports/comparison_camera.jpg').read_bytes(),check=True)
print(run('python3 -u ~/nano_app/benchmark_vision_20261102.py 8088 smol500',timeout=140),flush=True)
(root/'reports/vision_baseline.json').write_text(run('cat ~/nano_app/data/vision_benchmark_smol500.json'))
