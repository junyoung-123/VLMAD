import subprocess,time,os
from pathlib import Path
source=Path.home()/'nano_app/runtime/llama_qwen3'
end=time.monotonic()+240
while not (source/'CMakeLists.txt').exists():
 if time.monotonic()>end:raise RuntimeError('Source preparation did not finish')
 time.sleep(2)
args=['cmake','-S',str(source),'-B',str(source/'build'),'-DCMAKE_BUILD_TYPE=Release','-DGGML_CUDA=ON','-DCMAKE_CUDA_COMPILER=/usr/local/cuda/bin/nvcc','-DCMAKE_CUDA_ARCHITECTURES=87','-DLLAMA_BUILD_TESTS=OFF','-DLLAMA_BUILD_EXAMPLES=OFF','-DLLAMA_CURL=OFF']
subprocess.run(args,check=True)
subprocess.run(['cmake','--build',str(source/'build'),'--target','llama-server','-j','2'],check=True)
print('BUILD_COMPLETE',flush=True)
