"""Use SpeedJog's compiled tool translation for inference and planning."""
from pathlib import Path
import math
import re
import copy
import sys

# Legacy tools have no recorded jaw gap. Keep the previous GraspNet limit.
DEFAULT_OPENING_MM = 46.


def checked_opening(value):
    if type(value) not in (int, float) or not 5 <= value <= sys.float_info.max:
        raise ValueError('请填写夹爪最大净开口（两种模型的最小候选开口为 5 mm）')
    return float(value)


def opening_m(request):
    return checked_opening(request.get('max_opening_mm', DEFAULT_OPENING_MM)) / 1000.


def with_tool(config, xyz_m):
    if xyz_m is None:
        return config
    if (not isinstance(xyz_m, list) or len(xyz_m)!=3 or
            any(type(v) not in (float,int) or not math.isfinite(v) for v in xyz_m)):
        raise ValueError('工具 TCP 必须为法兰系三维平移')
    result=copy.deepcopy(config)
    result['calibration']['tcp_link6_to_link_e'].update(xyz_m=list(xyz_m), rpy_rad=[0.,0.,0.])
    return result


def physical_tip():
    """CAD midpoint of the fingers in link6, independent of the selected TCP."""
    header = Path(__file__).resolve().parents[2] / 'AxisJog/model_config.hpp'
    rows = re.findall(r'^\{6,-1,\{([^}]+)\},\{1,0,0,0,1,0,0,0,1\}\}, // link_e$',
                      header.read_text(encoding='utf8'), re.M)
    if len(rows) != 1:
        raise ValueError('缺少唯一的 link6 到 link_e 平移参数')
    xyz = [float(x) for x in rows[0].split(',')]
    if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
        raise ValueError('TCP 平移参数无效')
    return xyz


def load_profile(core, reference):
    cfg = core.load_simple_yaml(Path(reference) / 'grasp_pipeline/config/grasp_pipeline.yaml')
    cfg['calibration']['tcp_link6_to_link_e'].update(xyz_m=physical_tip(), rpy_rad=[0., 0., 0.])
    return cfg
