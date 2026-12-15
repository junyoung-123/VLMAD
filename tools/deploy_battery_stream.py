"""2026-11-10: restore charging-mode services and deploy battery-in-sensor-stream (robot bridge -> Nano receiver -> display)."""
from pathlib import Path
from device import run
root=Path(__file__).resolve().parents[1]
ROBOT='192.0.2.10';TAG='.before_battery_20261110'
B='/home/ubuntu/oak_camera_runtime/oak_to_nano_bridge.py'
print(run(f'test -e {B}{TAG} || cp -p {B} {B}{TAG}; ls -l {B}{TAG}',robot=ROBOT,timeout=40))
run(f'cat > {B}.new && python3 -m py_compile {B}.new && mv {B}.new {B}',robot=ROBOT,data=(root/'robot/oak_to_nano_bridge.py').read_text(),timeout=40)
for name in ['nano_live_receiver.py','turtlebot_display.py']:
    path='~/nano_app/'+name
    run(f'test -e {path}{TAG} || cp -p {path} {path}{TAG}')
    run(f'cat > {path}.new && python3 -m py_compile {path}.new && mv {path}.new {path}',data=(root/'nano_app'/name).read_text())
print(run('systemctl --user restart nano-live.service nano-display.service; sleep 3; systemctl --user is-active nano-live nano-display',timeout=40))
print(run('source /opt/ros/jazzy/setup.bash; timeout 15 ros2 service call /start_motor std_srvs/srv/Empty >/dev/null; '
          'systemctl --user start turtlebot4-lidar-autoheal robot-oak-stereo oak-to-nano-bridge semantic-path-planner; sleep 25; '
          'systemctl --user is-active turtlebot4-lidar-autoheal robot-oak-stereo oak-to-nano-bridge semantic-path-planner',robot=ROBOT,timeout=90))
print(run('sleep 5; cat ~/nano_app/data/robot_battery.json; echo; python3 -c "import json,time;d=json.load(open(\'/home/sequororin/nano_app/data/nano_stack_health.json\'));print({k:d.get(k) for k in [\'camera_online\',\'camera_age_seconds\',\'robot_scan_fresh\',\'robot_is_docked\']})"',timeout=40))
