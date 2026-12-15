"""SSH transport for the known Nano; no motor commands are generated here."""
import subprocess,shlex
NANO=['ssh','-o','BatchMode=yes','-o','ConnectTimeout=5','sequororin@192.168.55.1']
def run(command,robot=None,data=None,timeout=30):
    if robot:
        command='ssh -o BatchMode=yes -o ConnectTimeout=5 ubuntu@'+robot+' '+shlex.quote(command)
    p=subprocess.run(NANO+[command],input=data,text=True,capture_output=True,timeout=timeout)
    if p.returncode:raise RuntimeError(p.stderr+p.stdout)
    return p.stdout+p.stderr
