"""2026-11-10: deploy read-only battery telemetry (robot gateway status -> Nano guardian -> display top-right)."""
from pathlib import Path
import time
from device import run
root=Path(__file__).resolve().parents[1]
ROBOT='192.0.2.10';TAG='.before_battery_20261110'
G='/home/ubuntu/control_mode_runtime/control_gateway.py'
print(run(f'test -e {G}{TAG} || cp -p {G} {G}{TAG}; ls -l {G}{TAG}',robot=ROBOT,timeout=40))
run(f'cat > {G}.new && python3 -m py_compile {G}.new && mv {G}.new {G}',robot=ROBOT,data=(root/'robot/control_gateway.py').read_text(),timeout=40)
print(run('systemctl --user restart turtlebot-chat-mux.service; sleep 25; systemctl --user is-active turtlebot-chat-mux.service; tail -3 ~/control_mode_runtime/mux_supervisor.log 2>/dev/null; pgrep -af control_gateway.py | cut -c1-90',robot=ROBOT,timeout=90))
status=run('cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 timeout 20 python3 -c "from command_pipeline import Pipeline; print(Pipeline()._request({\'action\':\'status\'},False))"',timeout=40)
print('STATUS',status)
for name in ['nano_stack_guardian.py','turtlebot_display.py']:
    path='~/nano_app/'+name
    run(f'test -e {path}{TAG} || cp -p {path} {path}{TAG}')
    run(f'cat > {path}.new && python3 -m py_compile {path}.new && mv {path}.new {path}',data=(root/'nano_app'/name).read_text())
print(run('systemctl --user restart nano-stack-guardian.service nano-display.service; sleep 20; systemctl --user is-active nano-stack-guardian nano-display; python3 -c "import json;d=json.load(open(\'/home/sequororin/nano_app/data/nano_stack_health.json\'));print({k:d.get(k) for k in [\'robot_online\',\'robot_is_docked\',\'robot_battery_percent\',\'robot_battery_charging\',\'robot_battery_current_a\']})"',timeout=60))
