"""Download official Qwen weights and separate llama source on Nano; no inference on PC."""
import json,subprocess,urllib.request,time
from pathlib import Path
root=Path.home()/'nano_app';modeldir=root/'models/qwen3_vl_2b';modeldir.mkdir(exist_ok=True)
api='https://huggingface.co/api/models/Qwen/Qwen3-VL-2B-Instruct-GGUF/tree/main'
with urllib.request.urlopen(api,timeout=30) as r:files=json.load(r)
print('AVAILABLE',[(f.get('path'),f.get('size')) for f in files if f.get('path','').endswith('.gguf')],flush=True)
selected=[f for f in files if f.get('path','').endswith('.gguf') and ('Q4_K_M' in f['path'] or 'mmproj' in f['path'].lower())]
# Only one projection file, prefer F16 if several types exist.
weights=[f for f in selected if 'mmproj' not in f['path'].lower()]
projs=[f for f in selected if 'mmproj' in f['path'].lower()]
if not weights or not projs:raise RuntimeError('Official weight/projector pair not found')
proj=next((f for f in projs if 'f16' in f['path'].lower()),projs[0]);chosen=[weights[0],proj]
for f in chosen:
 path=modeldir/f['path'];expected=f['size']
 if path.exists() and path.stat().st_size==expected:continue
 tmp=path.with_suffix('.download')
 url='https://huggingface.co/Qwen/Qwen3-VL-2B-Instruct-GGUF/resolve/main/'+f['path']
 with urllib.request.urlopen(url,timeout=60) as r,tmp.open('wb') as out:
  total=0;last=time.monotonic()
  while True:
   b=r.read(4*1024*1024)
   if not b:break
   out.write(b);total+=len(b)
   if time.monotonic()-last>20:print('DOWNLOAD',f['path'],total,'/',expected,flush=True);last=time.monotonic()
 if tmp.stat().st_size!=expected:raise RuntimeError('Incomplete download')
 tmp.replace(path);print('SAVED',path,expected,flush=True)
modeldir.joinpath('source_manifest.json').write_text(json.dumps({'repository':'Qwen/Qwen3-VL-2B-Instruct-GGUF','files':chosen},indent=2))
source=root/'runtime/llama_qwen3'
if not source.exists():subprocess.run(['git','clone','--depth','1','https://github.com/ggml-org/llama.cpp.git',str(source)],check=True)
print('LLAMA_COMMIT',subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True),flush=True)
