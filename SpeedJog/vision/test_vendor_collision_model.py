"""Original mesh provenance and calibrated-frame regressions, no hardware."""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import urlparse
from urllib.request import url2pathname
import numpy as np
from vendor_collision_model import model_description, REFERENCE


class VendorModelTests(unittest.TestCase):
    def test_collision_surfaces_and_ignore_pairs_match_source(self):
        urdf,srdf,_=model_description()
        actual=ET.fromstring(urdf)
        original=ET.parse(REFERENCE/'src/s360eco_description/urdf/xacro/s360eco.xacro').getroot()
        for link in original.findall('link'):
            name=link.get('name')
            out=actual.find(f"link[@name='{name}']")
            self.assertEqual(len(out.findall('collision')),len(link.findall('collision')))
            for before,after in zip(link.findall('collision'),out.findall('collision')):
                bm,am=before.find('geometry/mesh'),after.find('geometry/mesh')
                if bm is not None:
                    p=Path(url2pathname(urlparse(am.get('filename')).path))
                    self.assertTrue(p.is_file())
                    self.assertEqual(p.name,Path(bm.get('filename')).name)
                else:
                    self.assertEqual(ET.tostring(before.find('geometry')),ET.tostring(after.find('geometry')))
        expected=ET.parse(REFERENCE/'src/s360eco_moveit/config/s360eco.srdf').getroot()
        pairs=lambda r:{tuple(sorted(x.attrib.items())) for x in r.findall('disable_collisions')}
        self.assertEqual(pairs(expected),pairs(ET.fromstring(srdf)))
        self.assertEqual(len(actual.findall('.//sphere')),0)

    def test_tcp_and_joint_bounds_match_deployed_calibration(self):
        urdf,_,model=model_description();r=ET.fromstring(urdf)
        tcp=r.find("joint[@name='Joint_e']/origin")
        np.testing.assert_allclose(np.fromstring(tcp.get('xyz'),sep=' '),model.joints[model.end-1][2])
        for i in range(6):
            bound=r.find(f"joint[@name='Joint{i+1}']/limit")
            self.assertLess(float(bound.get('upper')),model.limits[i])
            self.assertAlmostEqual(float(bound.get('upper')),model.limits[i]-.003,places=8)

if __name__=='__main__':unittest.main()
