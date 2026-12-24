"""Read-only PREOP snapshots are display-only even after a drive fault clears."""
import time
import unittest
from unittest.mock import patch
import relay
import standby


class StandbyTests(unittest.TestCase):
    def sample(self, status=8, code=0x2058, reg=5):
        words=[-87627,-144902,-31167,-191678,186095,-290671]+[status]*6+[code]*6+[reg]*6
        return standby.pack(('S '+' '.join(map(str,words))).encode(),100,1400100)

    def test_no_control_or_history(self):
        o=relay.Observation()
        d=standby.unpack(self.sample(),1450100,o.zero,o.signs)
        item,description=d
        self.assertAlmostEqual(item['q'][0],1.544347,places=5)
        self.assertIn('0x2058',description)
        self.assertIn('电压',description)
        self.assertEqual(item['age_ms'],1450)
        def forbidden(*a,**k):raise AssertionError('standby attempted control')
        s=relay.Session(observation=o,spawn=forbidden,gripper_run=forbidden,reset_run=forbidden,power_run=forbidden)
        o.latest={'fresh':False,'phase':'unavailable'}
        o.received=time.monotonic()
        o.proc=object()
        for raw in (self.sample(),self.sample(64,0,0)):
            with patch.object(standby,'snapshot',return_value=standby.unpack(raw,1500000,o.zero,o.signs)):
                result=s.view(0)
                self.assertEqual(result['source'],'preop-diagnostic')
                self.assertFalse(result['live'] or result['gripper_ready'] or result['controller']['ready'])
                self.assertFalse(s.power_view()['can_on'])
                with self.assertRaises(ValueError):s.enter(s.generation)
                with self.assertRaises(ValueError):s.reset_fault(s.generation)
                with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
                s.phase='connected'
                self.assertNotIn('q',s.view(0))
                s.phase='disconnected'

    def test_active_drive_without_bus_is_never_displayed_as_off(self):
        o=relay.Observation()
        d,msg=standby.unpack(self.sample(0x0237,0,0),1500000,o.zero,o.signs)
        self.assertEqual(d['controller']['enabled_axes'],[1,2,3,4,5,6])
        self.assertIn('仍报告使能',msg)
        self.assertIn('0x0237',msg)
        self.assertFalse(d['controller']['ready'])

    def test_invalid_samples(self):
        o=relay.Observation()
        for raw,now in ((self.sample(),1400000),(self.sample(),2900100),
                        (self.sample()[:-8]+bytes(8),1600000)):
            self.assertIsNone(standby.unpack(raw,now,o.zero,o.signs))
        with self.assertRaises(ValueError):standby.pack(b'S 100',1,2)

    def test_only_monitor_commands(self):
        import re
        self.assertEqual(set(re.findall(r'"\$ec" (\w+)',standby.REMOTE)),{'master','slaves','upload'})
        self.assertEqual(re.findall(r'upload -p "\$j" -t \w+ (\w+) 0',standby.REMOTE),
                         ['0x6064','0x6041','0x603f','0x1001'])

if __name__=='__main__':unittest.main()
