"""Schedule image inference on Nano without changing capture or motor services."""
import contextlib,fcntl,json,os,subprocess,time,uuid
from pathlib import Path
ROOT=Path(__file__).resolve().parent
LEASE=ROOT/'data/image_inference_lease.json'
WORKER='nano-semantic-vfm.service'

def lease_active(path=LEASE,now=None):
    now=time.time() if now is None else now
    try:
        record=json.loads(Path(path).read_text())
        remaining=float(record['expires_at'])-now
        pid=int(record['pid'])
        if not 0<remaining<=180 or pid<=1:return False
        os.kill(pid,0)
        return True
    except (OSError,ValueError,TypeError,KeyError):return False

def available_mb():
    for row in Path('/proc/meminfo').read_text().splitlines():
        if row.startswith('MemAvailable:'):return int(row.split()[1])/1024
    return 0

def systemctl(*args,check=False):
    return subprocess.run(['systemctl','--user',*args],capture_output=True,text=True,timeout=25,check=check)

@contextlib.contextmanager
def image_inference():
    if 'qwen' not in os.environ.get('NANO_VLM_MODEL_NAME','').lower():
        yield;return
    LEASE.parent.mkdir(exist_ok=True)
    with (LEASE.parent/'image_inference.lock').open('a') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:raise RuntimeError('다른 영상 질문을 처리 중입니다. 잠시 후 다시 시도하세요.')
        paused=False;token=uuid.uuid4().hex
        try:
            if available_mb()<2048 and systemctl('is-active','--quiet',WORKER).returncode==0:
                record={'pid':os.getpid(),'expires_at':time.time()+150,'token':token,'reason':'local_image_inference'}
                temp=LEASE.with_suffix('.tmp');temp.write_text(json.dumps(record));temp.replace(LEASE)
                systemctl('stop',WORKER,check=True);paused=True
            yield
        finally:
            try:
                if LEASE.exists() and json.loads(LEASE.read_text()).get('token')==token:LEASE.unlink()
            except (OSError,ValueError):pass
            if paused:systemctl('start','--no-block',WORKER)
            fcntl.flock(lock,fcntl.LOCK_UN)
