from pathlib import Path
from device import run
root=Path(__file__).resolve().parents[1]
for name in ['turtlebot_display.py','command_pipeline.py','robot_endpoint.py','auto_motion.py','auto_planner.py','vision_qa.py','semantic_navigation.py','semantic_vfm_worker.py','nano_live_receiver.py','nano_stack_guardian.py']:
    s=run('cat ~/nano_app/'+name)
    (root/'nano_app'/name).write_text(s)
    (root/'archive'/(name+'.original')).write_text(s)
print('Saved current Nano sources',flush=True)
print(run('~/nano_app/runtime/llama.cpp/build/bin/llama-server --version'))
