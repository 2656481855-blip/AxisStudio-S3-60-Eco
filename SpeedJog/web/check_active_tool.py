"""Offline session handover, no hardware or network."""
import io
import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock
import relay
import ipc_link


class ToolTests(unittest.TestCase):
    def test_switch(self):
        s=relay.Session()
        v=relay.VisionService.__new__(relay.VisionService)
        v.lock=threading.RLock()
        v.epoch=2
        v.state=dict(camera={},busy=False,plan={'id':'old'})
        v.frame=None
        v.preview=s._pending_program=s._pending_point=object()
        request=dict(revision='',tool=dict(id='tcp-a',name='夹爪',tcp_mm=[-5,.4,250]))
        with tempfile.TemporaryDirectory() as d:
            f=Path(d)/'tool.json'
            s.owner='moving'
            with self.assertRaises(ValueError):s.apply_tool(request,v,f)
            self.assertFalse(f.exists())
            s.owner=None
            r=s.apply_tool(request,v,f)
            self.assertEqual(relay.checked_tool(json.loads(f.read_text())),s.tool)
            self.assertEqual(s.tool_m,(-.005,.0004,.25))
            self.assertEqual(s.max_opening_mm,46)
            self.assertEqual(s.program_planner.keywords['tool_m'],s.tool_m)
            self.assertEqual(s.validate_segment.keywords['tool_m'],s.tool_m)
            self.assertFalse(v.preview or v.state['plan'] or s._pending_program or s._pending_point)
            with self.assertRaises(ValueError):s.apply_tool(request,v,f)
            v.state.update(plan={'id':'old-width'},candidates=[{'width_m':.04}])
            s.apply_tool(dict(revision=r['revision'],tool=dict(s.tool,max_opening_mm=82.5)),v,f)
            self.assertFalse(v.state['plan'] or v.state['candidates'])
            restored=relay.Session()
            restored.set_tool(relay.checked_tool(json.loads(f.read_text())))
            self.assertEqual(restored.max_opening_mm,82.5)
            self.assertEqual(restored.tool_m,s.tool_m)
            s.apply_tool(dict(revision=s.tool_revision,tool=dict(id='model-gripper',max_opening_mm=90)),v,f)
            self.assertIsNone(s.tool_m)
            self.assertEqual(s.max_opening_mm,90)
            s.apply_tool(dict(revision=s.tool_revision,tool=None),v,f)
            self.assertEqual(s.max_opening_mm,46)
            self.assertIsNone(s.tool_m)

    def test_invalid_opening(self):
        for value in (None,'60',True,0,4.9,float('inf'),float('nan')):
            with self.assertRaises(ValueError):
                relay.checked_tool(dict(id='tcp-test',name='测试',tcp_mm=[0,0,230],max_opening_mm=value))

    def test_tool_provenance_survives_restart_and_allows_another_profile(self):
        s=relay.Session()
        v=relay.VisionService.__new__(relay.VisionService)
        v.lock=threading.RLock()
        v.epoch=0
        v.frame=None
        key='0123456789abcdef0123'
        v.state=dict(camera={},busy=False,plan=None,calibration=dict(id=key))
        tool=dict(id='tcp-a',name='夹持中心',tcp_mm=[1.,2.,250.],calibration_id=key)
        with self.assertRaises(ValueError):relay.checked_tool(dict(tool,calibration_id='bad'))
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'tool.json'
            s.apply_tool(dict(revision=s.tool_revision,tool=tool),v,path)
            self.assertEqual(relay.checked_tool(json.loads(path.read_text())),tool)
            v.state['calibration']['id']='a'*20
            s.apply_tool(dict(revision=s.tool_revision,tool=tool),v,path)
            self.assertEqual(s.tool_m,(.001,.002,.25))
            self.assertEqual(json.loads(path.read_text()),tool)

    def test_ack(self):
        sock=Mock()
        sock.send.return_value=40
        xyz=[-.005,.0004,.25]
        sock.recv.side_effect=[bytes(104),ipc_link.TOOL.pack(36,ipc_link.TOOL_TYPE,3,0,*xyz)]
        self.assertEqual(ipc_link.bind_tool(sock,xyz),tuple(xyz))
        sock.recv.side_effect=[ipc_link.TOOL.pack(36,ipc_link.TOOL_TYPE,3,0,0.,0.,.25)]
        with self.assertRaises(ValueError):ipc_link.bind_tool(sock,xyz)
        s=relay.Session()
        s.tool_m=tuple(xyz)
        p=Mock(stdout=io.BytesIO(b'{"protocol":"AxisJog/1"}\n'))
        s.proc=p
        s.reader(p)
        self.assertIsNone(s.proc)
        self.assertIn('TCP',s.message)


if __name__=='__main__':unittest.main()
