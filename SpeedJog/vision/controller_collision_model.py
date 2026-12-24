"""MoveIt collision description derived from the deployed controller's frozen model."""
import itertools
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from grasp_geometry import FrozenModel


def model_description():
    model = FrozenModel()
    robot = ET.Element('robot', name='s360eco')
    semantic = ET.Element('robot', name='s360eco')
    group = ET.SubElement(semantic, 'group', name='manipulator')
    ET.SubElement(group, 'chain', base_link='base_link', tip_link='link_e')
    links = {}
    for name in model.names:
        links[name] = ET.SubElement(robot, 'link', name=name)
    for i, (parent, axis, position, rotation) in enumerate(model.joints, 1):
        name = model.names[i]
        joint = ET.SubElement(robot, 'joint', name=f'Joint{axis+1}' if axis >= 0 else 'fixed_'+name,
                              type='revolute' if axis >= 0 else 'fixed')
        ET.SubElement(joint, 'parent', link=model.names[parent])
        ET.SubElement(joint, 'child', link=name)
        rpy = (math.atan2(rotation[2, 1], rotation[2, 2]),
               math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0])),
               math.atan2(rotation[1, 0], rotation[0, 0]))
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, position)), rpy=' '.join(map(str, rpy)))
        if axis >= 0:
            ET.SubElement(joint, 'axis', xyz='0 0 1')
            limit = model.limits[axis]-.003-1e-9
            ET.SubElement(joint, 'limit', lower=str(-limit), upper=str(limit), effort='100', velocity='2.62' if axis<3 else '3.14')
    # Each self-collision pair needs the existing TOTAL 1 mm clearance, not 1 mm per body.
    for link, center, radius in zip(model.ball_links, model.ball_centers, model.ball_radii):
        collision = ET.SubElement(links[model.names[link]], 'collision')
        ET.SubElement(collision, 'origin', xyz=' '.join(map(str, center)))
        geometry = ET.SubElement(collision, 'geometry')
        ET.SubElement(geometry, 'sphere', radius=str(radius+.0005))
    enabled = {frozenset((model.names[model.ball_links[a]], model.names[model.ball_links[c]]))
               for a, b, c, d in model.pairs}
    for a, b in itertools.combinations(model.names, 2):
        if frozenset((a, b)) not in enabled:
            ET.SubElement(semantic, 'disable_collisions', link1=a, link2=b, reason='ControllerModel')
    return ET.tostring(robot, encoding='unicode'), ET.tostring(semantic, encoding='unicode'), model
