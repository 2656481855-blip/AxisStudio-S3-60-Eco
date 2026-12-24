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
            self.assertEqual(s.program_planner.keywords['tool_m'],s.tool_m)
            self.assertEqual(s.validate_segment.keywords['tool_m'],s.tool_m)
            self.assertFalse(v.preview or v.state['plan'] or s._pending_program or s._pending_point)
            with self.assertRaises(ValueError):s.apply_tool(request,v,f)
            s.apply_tool(dict(revision=r['revision'],tool=None),v,f)
            self.assertIsNone(s.tool_m)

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
