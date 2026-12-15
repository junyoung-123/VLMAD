import os,signal,json
from pathlib import Path
root=Path('/proc');procs={};targets=[]
for p in root.iterdir():
 if not p.name.isdigit():continue
 try:
  args=(p/'cmdline').read_bytes().split(b'\0');status=(p/'status').read_text()
  parent=int(next(x.split()[1] for x in status.splitlines() if x.startswith('PPid:')))
  procs[int(p.name)]=parent
  if args and b'python' in args[0] and any(a.endswith(b'/build_qwen_runtime_20261102.py') for a in args):targets.append(int(p.name))
 except (OSError,StopIteration,ValueError):pass
allpids=set(targets)
while True:
 extra={pid for pid,parent in procs.items() if parent in allpids}-allpids
 if not extra:break
 allpids|=extra
for pid in targets:
 try:os.kill(pid,signal.SIGSTOP)
 except ProcessLookupError:pass
for pid in allpids-set(targets):
 try:os.kill(pid,signal.SIGSTOP)
 except ProcessLookupError:pass
records=[]
for pid in allpids:
 try:records.append({'pid':pid,'start':Path(f'/proc/{pid}/stat').read_text().split()[21]})
 except OSError:pass
(Path.home()/'nano_app/data/paused_cuda_build.json').write_text(json.dumps(records))
print('PAUSED_CUDA_BUILD_PROCESSES',len(records),flush=True)
