from pathlib import Path
import subprocess
root=Path.home()/'nano_app/runtime/llama_qwen3'
subprocess.run(['cmake','-S',str(root),'-B',str(root/'build_cpu'),'-DCMAKE_BUILD_TYPE=Release','-DGGML_CUDA=OFF','-DLLAMA_BUILD_TESTS=OFF','-DLLAMA_BUILD_EXAMPLES=OFF','-DLLAMA_CURL=OFF'],check=True)
subprocess.run(['cmake','--build',str(root/'build_cpu'),'--target','llama-server','-j','2'],check=True)
print('CPU_BUILD_COMPLETE',flush=True)
