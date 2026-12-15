"""Release only our paused optional build processes, verified against PID start times."""
import json,os,signal
from pathlib import Path
p=Path.home()/'nano_app/data/paused_cuda_build.json'
records=json.loads(p.read_text()) if p.exists() else []
valid=[]
for r in records:
 try:
  if Path(f'/proc/{r["pid"]}/stat').read_text().split()[21]==r['start']:valid.append(r['pid'])
 except OSError:pass
for sig in [signal.SIGTERM,signal.SIGCONT]:
 for pid in valid:
  try:os.kill(pid,sig)
  except ProcessLookupError:pass
if p.exists():p.unlink()
print('STOPPED_OPTIONAL_CUDA_BUILD',len(valid),flush=True)
