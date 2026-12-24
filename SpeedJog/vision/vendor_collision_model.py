"""Original competition URDF/STL collision surfaces, not generated spheres.

The reference mesh files match the user's original competition package. Only
local mesh paths, the calibrated TCP and deployed joint bounds are adapted.
The original gripper Open group state (all three dummy joints zero) is retained.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
from grasp_geometry import FrozenModel

REFERENCE = Path(__file__).resolve().parents[2] / 'Heatmap-grasp-reference'


def model_description():
    description = REFERENCE / 'src/s360eco_description'
    robot = ET.parse(description/'urdf/xacro/s360eco.xacro').getroot()
    semantic = ET.parse(REFERENCE/'src/s360eco_moveit/config/s360eco.srdf').getroot()
    model = FrozenModel()  # current calibrated chain/physical limits, not spheres
    for mesh in robot.iter('mesh'):
        original = mesh.get('filename')
        prefix = 'package://s360eco_description/'
        if not original.startswith(prefix):
            raise ValueError('Unexpected mesh source: '+original)
        path = description / original[len(prefix):]
        if not path.is_file():
            raise FileNotFoundError(path)
        mesh.set('filename', path.resolve().as_uri())
    for joint in robot.findall('joint'):
        name = joint.get('name')
        if name in [f'Joint{i}' for i in range(1,7)]:
            limit = float(model.limits[int(name[-1])-1])-.003-1e-9
            joint.find('limit').set('lower',str(-limit))
            joint.find('limit').set('upper',str(limit))
        elif name == 'Joint_e':
            _, _, position, rotation = model.joints[model.end-1]
            joint.find('origin').set('xyz',' '.join(map(str,position)))
            joint.find('origin').set('rpy','0 0 0')
    return ET.tostring(robot,encoding='unicode'), ET.tostring(semantic,encoding='unicode'), model
