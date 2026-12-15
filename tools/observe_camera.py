from pathlib import Path
import subprocess
from device import NANO,run
root=Path(__file__).resolve().parents[1]
r=subprocess.run(NANO+['cat ~/nano_app/data/camera_latest.jpg'],capture_output=True,check=True)
(root/'reports/comparison_camera.jpg').write_bytes(r.stdout)
print(run('cat ~/nano_app/data/live_status.txt; cat ~/nano_app/data/nano_stack_health.json'))
