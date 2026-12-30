"""Run the hardware receiver's validator without sockets, power or motion."""
import json
from functools import lru_cache
import hashlib
import math
import os
from pathlib import Path
import subprocess


def checker():
    return Path(os.environ.get('AXIS_PATH_CHECK_BINARY') or
                Path(__file__).resolve().parents[1]/'bin/check_program_upload')


@lru_cache(maxsize=4)
def installed_frame(binary):
    # Snapshot only at process startup. Changing a camera or a TCP must not
    # change the kinematics of a running controller.
    path = binary.with_name('robot_frame.json')
    if not path.exists():
        return None  # unmodified controller installation
    frame = json.loads(path.read_text(encoding='utf-8'))
    from multiview import vision_bias
    if frame['schema'] != 1 or frame['offsets_deg'] is None:
        raise ValueError('机械臂坐标参数无效')
    vision_bias(frame['offsets_deg'])
    for name in ('check_program_upload','check_segment','program_planner'):
        if hashlib.sha256(binary.with_name(name).read_bytes()).hexdigest() != frame['sha256'][name]:
            raise ValueError('本地运动模型版本不一致，需同步 '+name)
    return frame


def validate(nodes, *, offsets_deg=None, tool_m=None):
    binary = checker()
    frame = installed_frame(binary)
    command = [str(binary)]
    lines = [str(len(nodes))]
    if frame:
        expected = frame['offsets_deg']
        if offsets_deg is None or len(offsets_deg)!=6 or not all(
                math.isclose(a,b,abs_tol=1e-10) for a,b in zip(offsets_deg,expected)):
            raise ValueError('轨迹和控制器使用了不同的关节修正量')
        if tool_m is not None:
            if len(tool_m)!=3 or not all(map(math.isfinite,tool_m)):
                raise ValueError('TCP 坐标无效')
            command.append('--tool')
            lines.insert(0,' '.join(map(str,tool_m)))
    for node in nodes:
        lines.append(' '.join(map(str, [node['t_us'], *node['q'], *node['v']])))
    result = subprocess.run(command, input='\n'.join(lines)+'\n', capture_output=True,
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
