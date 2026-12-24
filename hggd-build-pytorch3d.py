"""Build PyTorch3D only in the isolated HGGD environment (WSL)."""
import os
from pathlib import Path
import subprocess

root = Path.home()
venv = root / 'venvs/hggd'
cuda = Path(os.environ.get('CUDA_HOME', root / 'ESTUN_ros_ws/deploy/cuda-12.8'))
source = root / 'third_party/pytorch3d-hggd'
env = os.environ.copy()
env.update(CUDA_HOME=str(cuda), CUB_HOME=str(cuda / 'include'),
           FORCE_CUDA='1', TORCH_CUDA_ARCH_LIST=env.get('TORCH_CUDA_ARCH_LIST', '12.0'), MAX_JOBS='3')
includes = [str(p) for p in (venv / 'lib/python3.12/site-packages/nvidia').glob('*/include')]
env['CPATH'] = ':'.join([str(cuda / 'include')] + includes)
with (source.parent / 'pytorch3d-hggd-build.log').open('w') as log:
    result = subprocess.run([str(venv / 'bin/python'), '-m', 'pip', 'install', '.',
                             '--no-build-isolation', '--no-deps'],
                            cwd=source, env=env, stdout=log, stderr=subprocess.STDOUT)
raise SystemExit(result.returncode)
