"""Run the hardware receiver's validator without sockets, power or motion."""
import json
import os
from pathlib import Path
import subprocess


def validate(nodes):
    binary = Path(os.environ.get('AXIS_PATH_CHECK_BINARY') or
                  Path(__file__).resolve().parents[1]/'bin/check_program_upload')
    lines = [str(len(nodes))]
    for node in nodes:
        lines.append(' '.join(map(str, [node['t_us'], *node['q'], *node['v']])))
    result = subprocess.run([str(binary)], input='\n'.join(lines)+'\n', capture_output=True,
                            text=True, timeout=30)
    try:
        output = json.loads(result.stdout)
    except ValueError:
        raise ValueError('控制器同源轨迹校验器未返回有效结果')
    if result.returncode or not output.get('valid'):
        index = output.get('index')
        reason = '几何/关节范围' if output.get('geometry') is False else '速度、加速度或节点时序'
        output.update(clear=False, message=f'控制器同源校验拒绝第{index+1 if index is not None else "末尾"}点：{reason}，未上传')
    return output
