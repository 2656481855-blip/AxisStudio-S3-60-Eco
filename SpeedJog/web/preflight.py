"""Check a straight joint-space segment against the controller's local model."""
import math
import os
from pathlib import Path, PurePosixPath
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def validate_segment(q0, q1, *, tool_m=None):
    """Both poses are six joint angles in radians. No hardware access."""
    args = []
    for pose in (q0, q1):
        if not isinstance(pose, (list, tuple)) or len(pose) != 6:
            raise ValueError('规划需要六轴关节角')
        for value in pose:
            if type(value) not in (int, float) or not -math.pi <= value <= math.pi:
                raise ValueError('关节角无效或超出范围')
            args.append(repr(float(value)))
    if tool_m is not None:args.extend(map(repr,tool_m))
    checker = ROOT / 'bin' / 'check_segment'
    if not checker.is_file():
        raise ValueError('缺少本机路径检查程序')
    if os.name == 'nt':
        if len(ROOT.drive) != 2 or not ROOT.drive.endswith(':'):
            raise ValueError('请将规划程序放在本机盘符目录中')
        workdir = PurePosixPath('/mnt', ROOT.drive[0].lower(), *ROOT.parts[1:])
        command = ['wsl.exe', '-d', 'Ubuntu-24.04', '--cd', str(workdir),
                   '--exec', './bin/check_segment']
    else:
        command = [str(checker)]
    try:
        result = subprocess.run(command + args, stdin=subprocess.DEVNULL,
                                capture_output=True, timeout=8,
                                creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise ValueError('本机路径检查启动失败或超时') from exc
    if result.returncode != 0 or result.stdout.strip() != b'OK':
        raise ValueError({
            2: '起点未通过关节限位或碰撞检查',
            3: '目标未通过关节限位或碰撞检查',
            4: '中间路径未通过碰撞检查，请调整点位',
            64: '规划关节角格式无效',
        }.get(result.returncode, '未取得有效的本机路径检查结果'))
