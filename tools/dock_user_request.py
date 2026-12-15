from pathlib import Path
import subprocess,shlex
from device import run,NANO
root=Path(__file__).resolve().parents[1]
print(run('cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 python3 -c '+shlex.quote('from command_pipeline import Pipeline; print(Pipeline()._request({"action":"stop"},False))')),flush=True)
cmd='ssh -o BatchMode=yes -o ConnectTimeout=5 ubuntu@192.0.2.10 '+shlex.quote('source /opt/ros/jazzy/setup.bash; source /etc/turtlebot4/setup.bash; python3 -u -')
with (root/'reports/dock_attempt_20261102.log').open('w') as log:
    proc=subprocess.Popen(NANO+[cmd],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
    proc.stdin.write((root/'robot/dock_once.py').read_text());proc.stdin.close()
    for line in proc.stdout:
        print(line,end='',flush=True);log.write(line);log.flush()
    print('REMOTE_EXIT',proc.wait(),flush=True)
