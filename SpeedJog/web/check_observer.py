"""No real SSH, motion, or power operations."""
import math
import time
import unittest
from unittest.mock import patch

import ipc_link
import relay


class ObservationTests(unittest.TestCase):
    def frame(self, header=56, first=.4):
        return ipc_link.JOINT_FRAME.pack(header,10,1,0,0,first,1.,.55,-.23,.7,1.84,0,0,0,0)

    def test_bad_data(self):
        for raw in (self.frame()[:-1], self.frame(57), self.frame(first=math.nan), self.frame(first=21)):
            with self.assertRaises(ValueError):ipc_link.legacy_frame(raw)

    def test_busy_does_not_use_port(self):
        with patch.object(ipc_link.Path,'read_text',return_value='test.out\n'), \
             patch.object(ipc_link,'legacy_peers',return_value=[b'127.0.0.1:34569']), \
             patch.object(ipc_link,'publish_observation') as send, \
             patch.object(ipc_link.socket,'create_connection') as connect:
            self.assertEqual(ipc_link.observe_competition(2),69)
            connect.assert_not_called()
            self.assertEqual(send.call_args[0][0]['phase'],'busy')

    def test_yield_and_fragmentation(self):
        data=self.frame()
        stamps=[1,1,1.1,1.1,1.1,1.1,1.2,1.2,2,2,2,2]
        with patch.object(ipc_link.Path,'read_text',return_value='test.out\n'), \
             patch.object(ipc_link,'legacy_peers',side_effect=[[],[b'127.0.0.1:32100'],[b'127.0.0.1:32100',b'127.0.0.1:34561']]), \
             patch.object(ipc_link,'publish_observation') as send, \
             patch.object(ipc_link.time,'monotonic',side_effect=stamps), \
             patch.object(ipc_link.select,'select',side_effect=lambda r,*a:([r[1]],[],[])), \
             patch.object(ipc_link.socket,'create_connection') as connect:
            stream=connect.return_value.__enter__.return_value
            stream.getsockname.return_value=('127.0.0.1',32100)
            stream.recv.side_effect=[data[:9],data[9:]]
            self.assertEqual(ipc_link.observe_competition(2),69)
            connect.assert_called_once_with(('127.0.0.1',11002),timeout=1.)
            stream.send.assert_not_called()
            stream.sendall.assert_not_called()
            self.assertEqual([c[0][0]['phase'] for c in send.call_args_list],['legacy','busy'])

    def test_measurement_never_grants_control(self):
        def forbid(*a,**k):raise AssertionError('unexpected actuator')
        o=relay.Observation(spawn=forbid)
        o.received=time.monotonic()
        o.latest=dict(ipc_link.legacy_frame(self.frame()),ready=True,point_move=True)
        s=relay.Session(observation=o,spawn=forbid,gripper_run=forbid,reset_run=forbid,power_run=forbid)
        v=s.view(0)
        self.assertAlmostEqual(v['q'][0],.4)
        self.assertFalse(v['live'] or v['gripper_ready'] or v['controller']['ready'] or v['controller']['point_move'])
        self.assertEqual(v['source'],'legacy-11002')
        with self.assertRaises(ValueError):s.enter(s.generation)
        with self.assertRaises(ValueError):s.reset_fault(s.generation)
        with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
        o.received-=.31
        self.assertNotIn('q',s.view(0))


if __name__=='__main__':unittest.main()
