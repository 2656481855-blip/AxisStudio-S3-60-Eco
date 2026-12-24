"""Bounded offline planning with the same kinematics/collision model as the IPC."""
import math
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
from point_move import _joints, LIMITS

ROOT = Path(__file__).resolve().parents[1]

def checked_joints(q, label):
    try:
        return _joints(q)
    except ValueError as exc:
        if isinstance(q, list) and len(q) == 6:
            for axis, (value, limit) in enumerate(zip(q, LIMITS), 1):
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f'{label}：J{axis} 的关节角无效') from exc
                if abs(value) >= limit-.003:
                    raise ValueError(f'{label}：J{axis} 为 {math.degrees(value):.3f}°，'
                                     f'允许范围为 ±{math.degrees(limit-.003):.3f}°（不含边界）') from exc
        raise ValueError(f'{label}：需要有效的六轴关节角') from exc


def plan(start, blocks, points, *, tool_m=None):
    if (type(blocks) is not list or not 1 <= len(blocks) <= 100 or
            type(points) is not list or not 1 <= len(points) <= 500):
        raise ValueError('单次程序支持 1–100 个运动块、最多 500 个点位')
    by_id = {}
    for p in points:
        if (type(p) is not dict or type(p.get('id')) is not str or
                not re.fullmatch(r'p[a-z0-9_-]{1,50}', p['id']) or p['id'] in by_id or
                type(p.get('q')) is not list or len(p['q']) != 6 or
                any(type(v) not in (int,float) or not math.isfinite(v) for v in p['q'])):
            raise ValueError('点位编号或关节角无效')
        by_id[p['id']] = p
    def ref(key):
        if type(key) is not str or key not in by_id:
            raise ValueError('运动块未选择有效点位')
        p = by_id[key]
        name = p.get('name')
        label = '点位 '+(name[:32] if isinstance(name, str) and name.strip() else key)
        q = checked_joints([math.radians(v) for v in p['q']], label)
        return ' '.join(map(repr, q))
    # Unused saved points must not block this program. Referenced endpoints
    # and MoveC via points retain the same controller joint bounds.
    lines = [str(len(blocks)), ' '.join(map(repr, checked_joints(list(start), '当前实测姿态')))]
    for b in blocks:
        if type(b) is not dict or b.get('type') not in ('MoveJ','MoveL','MoveC'):
            raise ValueError('只支持 MoveJ、MoveL、MoveC')
        kind = ('MoveJ','MoveL','MoveC').index(b['type'])
        speed = b.get('speed')
        if type(speed) not in (int,float) or not 1 <= speed <= (40 if kind else 20):
            raise ValueError('运动块速度超出范围')
        lines.extend((f'{kind} {speed!r}', ref(b.get('target'))))
        if kind == 2:
            lines.append(ref(b.get('via')))
    binary = ROOT / 'bin/program_planner'
    if tool_m is not None:
        lines.insert(0,'TCP '+' '.join(map(repr,tool_m)))
    if not binary.is_file():
        raise ValueError('缺少本机运动规划程序')
    command = [str(binary)]
    if os.name == 'nt':
        directory = PurePosixPath('/mnt',ROOT.drive[0].lower(),*ROOT.parts[1:])
        command = ['wsl.exe','-d','Ubuntu-24.04','--cd',str(directory),'--exec','./bin/program_planner']
    try:
        result = subprocess.run(command,input=('\n'.join(lines)+'\n').encode('ascii'),
            capture_output=True,timeout=20,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
    except (OSError,subprocess.TimeoutExpired) as exc:
        raise ValueError('本机规划器启动失败或超时') from exc
    if result.returncode:
        detail = result.stderr.decode('utf-8',errors='replace').strip()[:240]
        raise ValueError('无法生成运动路径：'+(detail or '请检查本机 WSL 运行状态'))
    if len(result.stdout)>2_500_000:
        raise ValueError('规划输出超出限制')
    rows = result.stdout.decode('ascii').splitlines()
    count = int(rows[0])
    if not 2 <= count <= 4097 or len(rows)!=count+1:
        raise ValueError('规划器返回了无效轨迹')
    nodes=[]
    for line in rows[1:]:
        fields=line.split()
        if len(fields)!=17:
            raise ValueError('规划节点无效')
        t=int(fields[0]);values=list(map(float,fields[1:16]));block=int(fields[16])
        if (not all(map(math.isfinite,values)) or not 0<=block<len(blocks) or
                not 0<=t<=85_000_000 or (nodes and not 0<t-nodes[-1]['t_us']<=50_000)):
            raise ValueError('规划时间或数值无效')
        q=list(checked_joints(values[:6], f'第 {block+1} 块规划轨迹'));v=values[6:12]
        if max(map(abs,v))>math.radians(20)+1e-8:
            raise ValueError('规划关节速度超限')
        nodes.append(dict(t_us=t,q=q,v=v,block=block))
    if nodes[0]['t_us'] or any(nodes[0]['v']) or any(nodes[-1]['v']):
        raise ValueError('规划首末状态无效')
    return nodes
