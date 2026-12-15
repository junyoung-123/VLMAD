from pathlib import Path
from device import run
root=Path(__file__).resolve().parents[1]
run('cat > ~/nano_app/command_pipeline.py',data=(root/'nano_app/command_pipeline.py').read_text())
print(run('cd ~/nano_app && PYTHONDONTWRITEBYTECODE=1 python3 tests/test_local_control.py && PYTHONDONTWRITEBYTECODE=1 python3 -m unittest test_chat_intent_20261015 test_nano_guardian_identity_20261016 2>&1'))
print(run('systemctl --user restart nano-live nano-display; systemctl --user is-active nano-live nano-display sequor-capture-autoboot'))
