"""Offline tests. Only an ephemeral loopback test server; no SSH or robot access."""
import http.client
import io
import json
from pathlib import Path
import tempfile
import types
import threading
import time
import unittest
from unittest.mock import patch
import ipc_link
import relay
from presses import COMMAND


def sample(**extra):
    return dict(protocol='AxisJog/1', t=100000, token=0, state=1, reason=0,
                stationary=True, q=[0.] * 6, xyz=[0.] * 3, rate=0., **extra)


class PipeProcess:
    def __init__(self):
        self.stdin = io.BytesIO()
        self.stdout = io.BytesIO()
    def poll(self):
        return None
    def wait(self, timeout=None):
        return 0


class Tests(unittest.TestCase):
    def test_manual_reconnect_is_observation_only(self):
        calls=[]
        def spawn(args, **kwargs):
            calls.append(args)
            return PipeProcess()
        s=relay.Session(observation=relay.Observation(spawn=spawn))
        with self.assertRaises(ValueError):s.reconnect_observer('old')
        s.phase='connected'
        with self.assertRaises(ValueError):s.reconnect_observer(s.generation)
        s.phase='disconnected'
        s.reconnect_observer(s.generation)
        with self.assertRaises(ValueError):s.reconnect_observer(s.generation)
        self.assertEqual(calls,[relay.OBSERVE_SSH])
        self.assertIsNone(s.proc)
        self.assertEqual(s.phase,'disconnected')

    def test_gripper_single_command_idle_and_pending_interlocks(self):
        observed={'q':[0.]*6,'controller':{'ready':True,'locked':False,'session':False,'state':0}}
        observation=types.SimpleNamespace(view=lambda:(observed,''))
        calls=[]
        def runner(args,**kwargs):
            calls.append(args)
            command='open' if args[-1].endswith('--gripper-open') else 'close'
            return types.SimpleNamespace(returncode=0,stdout=json.dumps({'ok':True,'command':command,'output':254 if command=='open' else 255}).encode())
        s=relay.Session(observation=observation,gripper_run=runner)
        self.assertTrue(s.view(0)['gripper_ready'])
        self.assertEqual(calls,[],'readiness must not issue any command')
        with self.assertRaises(ValueError):s.gripper_command('old','open')
        with self.assertRaises(ValueError):s.gripper_command(s.generation,'write 7')
        self.assertEqual(s.gripper_command(s.generation,'open'),dict(ok=True,command='open',output=255))
        self.assertTrue(calls[-1][-1].endswith('--gripper-close'))
        self.assertEqual(len(calls),1)
        self.assertIsNone(s.proc)
        # A connected, stationary Idle session does not need to be left first.
        s.proc=PipeProcess();s.phase='connected';s.latest=sample();s.received=time.monotonic()
        observed['controller'].update(session=True,state=1)
        self.assertTrue(s.view(0)['gripper_ready'])
        self.assertEqual(s.gripper_command(s.generation,'close'),dict(ok=True,command='close',output=254))
        self.assertTrue(calls[-1][-1].endswith('--gripper-open'))
        self.assertEqual(len(calls),2)
        self.assertEqual(s.proc.stdin.getvalue(),b'')
        s.owner='a'*32
        with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
        s.owner=None
        for key,value in [('locked',True),('ready',False),('state',2)]:
            before=observed['controller'][key];observed['controller'][key]=value
            with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
            observed['controller'][key]=before
        observed.pop('q')
        with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
        observed['q']=[0.]*6
        def pending_runner(args,**kwargs):
            self.assertTrue(s.gripper_pending)
            with self.assertRaises(ValueError):s.enter(s.generation)
            with self.assertRaises(ValueError):s.reset_fault(s.generation)
            with self.assertRaises(ValueError):s.apply({'op':'start'})
            with self.assertRaises(ValueError):s.gripper_command(s.generation,'close')
            # Release and leave remain serviceable while the one-shot SSH waits.
            s.apply({'op':'stop','generation':s.generation,'id':'a'*32})
            s.disconnect()
            return runner(args,**kwargs)
        s.gripper_run=pending_runner;s.received=time.monotonic()
        s.gripper_command(s.generation,'open')
        self.assertFalse(s.gripper_pending)
        self.assertIsNone(s.proc)
        observed['controller'].update(session=False,state=0)
        def failed_runner(args,**kwargs):
            calls.append(args)
            raise relay.subprocess.TimeoutExpired(args,10)
        s.gripper_run=failed_runner
        before=len(calls)
        with self.assertRaisesRegex(ValueError,'不会自动重试'):s.gripper_command(s.generation,'open')
        self.assertEqual(len(calls),before+1)
        self.assertFalse(s.gripper_pending)

    def test_reversed_gripper_rejects_receipt_echoing_the_ui_command(self):
        observed={'q':[0.]*6,'controller':{'ready':True,'locked':False,'session':False,'state':0}}
        calls=[]
        def wrong_receipt(args,**kwargs):
            calls.append(args)
            return types.SimpleNamespace(returncode=0,stdout=b'{"ok":true,"command":"open","output":254}')
        s=relay.Session(observation=types.SimpleNamespace(view=lambda:(observed,'')),gripper_run=wrong_receipt)
        with self.assertRaisesRegex(ValueError,'回执与请求不匹配'):
            s.gripper_command(s.generation,'open')
        self.assertEqual(calls,[relay.GRIPPER_SSH['close']])
        self.assertFalse(s.gripper_pending)

    def test_gripper_ipc_fixed_commands_root_peer_and_receipt(self):
        endpoint=types.SimpleNamespace(lstat=lambda:types.SimpleNamespace(st_mode=0o140660,st_uid=0))
        class Socket:
            uid=0
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def settimeout(self,value):self.timeout=value
            def connect(self,path):self.path=path
            def getsockopt(self,*args):return ipc_link.struct.pack('3i',123,self.uid,0)
            def send(self,payload):self.sent.append(payload);return len(payload)
            def recv(self,size):return json.dumps({'ok':True,'command':self.command,'output':255}).encode()
        sock=Socket()
        with patch.object(ipc_link.socket,'AF_UNIX',1,create=True), \
             patch.object(ipc_link.socket,'SO_PEERCRED',17,create=True), \
             patch.object(ipc_link.socket,'SOCK_SEQPACKET',5,create=True), \
             patch.object(ipc_link.socket,'socket',return_value=sock):
            for command,payload in [('open',b'OPEN\n'),('close',b'CLOSE\n')]:
                sock.command=command;sock.sent=[]
                self.assertEqual(ipc_link.gripper(command,endpoint)['output'],255)
                self.assertEqual(sock.sent,[payload])
                self.assertLessEqual(sock.timeout,2.)
            sock.uid=1000;sock.sent=[]
            with self.assertRaises(ValueError):ipc_link.gripper('open',endpoint)
            self.assertEqual(sock.sent,[])
            with self.assertRaises(ValueError):ipc_link.gripper('arbitrary',endpoint)

    def test_default_is_readonly_and_no_spawn(self):
        calls = []
        s = relay.Session(spawn=lambda *a, **k: calls.append(a), observer=lambda a: {})
        d = s.view(0)
        self.assertFalse(d['live'])
        self.assertEqual(d['session'], 'disconnected')
        self.assertEqual(calls, [])
        with self.assertRaises(ValueError):
            s.apply({'op': 'start'})

    def test_independent_observation_never_arms_or_uses_legacy_service(self):
        calls = []
        p = PipeProcess()
        o = relay.Observation(spawn=lambda args, **kw: calls.append(args) or p)
        with patch('threading.Thread.start'):
            o.start()
        self.assertEqual(len(calls), 1)
        self.assertTrue(calls[0][-1].endswith('--observe'))
        self.assertEqual(p.stdin.getvalue(), b'')
        o.latest = dict(protocol='SpeedJogObserve/1', fresh=True, sampled_us=123456,
                        actual=[0]*6, age_ms=1, communication_ready=True,
                        initialized=True, ready=True, locked=False, session=False,state=0,reason=0)
        o.received = time.monotonic()
        def forbidden(_):raise AssertionError('old local service queried')
        s = relay.Session(observer=forbidden, observation=o)
        d = s.view(0)
        self.assertEqual(d['source'], 'speedjog-observe')
        self.assertEqual(len(d['q']), 6)
        self.assertFalse(d['live'])
        self.assertEqual(d['session'], 'disconnected')
        self.assertIsNone(s.proc)
        with self.assertRaises(ValueError):s.apply({'op':'start'})
        o.latest.update(locked=True,state=5,reason=8)
        fault=s.view(0)
        self.assertEqual((fault['state'],fault['reason']),(5,8))
        self.assertTrue(fault['controller']['locked'])
        self.assertFalse(fault['live'])
        self.assertFalse(fault['stationary'])
        # Even good observed positions cannot substitute for motion feedback.
        s.phase='connected'
        self.assertNotIn('q',s.view(0))
        o.close()

    def test_remote_observe_reads_root_file_only_and_rejects_stale(self):
        data=dict(version=1,sampled_us=1000000,updated_us=1010000,actual=[0]*6,
                  drive_states=[0x27]*6,modes=[8]*6,displays=[8]*6,
                  communication_ready=True,initialized=True,ready=True,
                  locked=False,session=False,state=0,reason=0)
        raw=json.dumps(data).encode()
        info=types.SimpleNamespace(st_mode=0o100644,st_uid=0,st_size=len(raw))
        with patch.object(ipc_link.os,'O_NOFOLLOW',0,create=True), patch.object(ipc_link.os,'O_CLOEXEC',0,create=True), \
             patch.object(ipc_link.os,'open',return_value=99),patch.object(ipc_link.os,'read',return_value=raw), \
             patch.object(ipc_link.os,'close'),patch.object(ipc_link.os,'fstat',return_value=info), \
             patch.object(ipc_link.socket,'socket',side_effect=AssertionError('owner socket opened')):
            self.assertTrue(ipc_link.read_observation(now_us=1100000)['fresh'])
            self.assertFalse(ipc_link.read_observation(now_us=1400000)['fresh'])
            info.st_uid=1000
            with self.assertRaises(ValueError):ipc_link.read_observation(now_us=1100000)

    def test_reset_is_explicit_fresh_and_never_enters_motion(self):
        observed={'q':[0.]*6,'t':100000,'age_ms':0,'controller':{'pid':123,'state':5,
                  'communication_ready':True,'locked':True,'session':False}}
        observation=types.SimpleNamespace(view=lambda:(observed,''))
        calls=[]
        def runner(args,**kwargs):
            calls.append(args)
            return types.SimpleNamespace(returncode=0,stdout=b'{"ok":true}')
        s=relay.Session(observation=observation,reset_run=runner)
        original=s.generation
        with self.assertRaises(ValueError):s.reset_fault('old')
        s.proc=PipeProcess()
        with self.assertRaises(ValueError):s.reset_fault(original)
        s.proc=None
        observed.pop('q')
        with self.assertRaises(ValueError):s.reset_fault(original)
        observed['q']=[0.]*6
        self.assertEqual(calls,[])
        s.reset_fault(original)
        self.assertEqual(len(calls),1)
        self.assertTrue(calls[0][-1].endswith('--reset 123'))
        self.assertNotEqual(s.generation,original)
        self.assertIsNone(s.proc)
        self.assertIsNone(s.owner)
        self.assertEqual(s.phase,'disconnected')
        with self.assertRaises(ValueError):s.reset_fault(original)
        self.assertEqual(len(calls),1,'no duplicate reset with retired generation')
        s.reset_run=lambda *a,**k:types.SimpleNamespace(returncode=69,stdout=b'{"ok":false,"error":"not stationary"}')
        current=s.generation
        with self.assertRaisesRegex(ValueError,'not stationary'):s.reset_fault(current)
        self.assertEqual(s.generation,current)
        self.assertFalse(s.reset_pending)

    def test_reset_client_has_only_one_fixed_command(self):
        endpoint=types.SimpleNamespace(lstat=lambda:types.SimpleNamespace(st_mode=0o140660,st_uid=0))
        class Socket:
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def settimeout(self,value):self.timeout=value
            def connect(self,path):self.path=path
            def getsockopt(self,*args):return ipc_link.struct.pack('3i',123,0,0)
            def send(self,payload):self.payload=payload;return len(payload)
            def recv(self,size):return b'{"ok":true}'
        sock=Socket()
        with patch.object(ipc_link.socket,'AF_UNIX',1,create=True), \
             patch.object(ipc_link.socket,'SO_PEERCRED',17,create=True), \
             patch.object(ipc_link.socket,'SOCK_SEQPACKET',5,create=True), \
             patch.object(ipc_link.socket,'socket',return_value=sock):
            self.assertEqual(ipc_link.reset_lock(endpoint),{'ok':True})
            self.assertEqual(ipc_link.reset_lock(endpoint,expected_pid=123),{'ok':True})
            sock.payload=None
            with self.assertRaisesRegex(ValueError,'进程已变化'):
                ipc_link.reset_lock(endpoint,expected_pid=124)
            self.assertIsNone(sock.payload,'PID mismatch must be rejected before RESET')
            ipc_link.reset_lock(endpoint,expected_pid=123)
        self.assertEqual(sock.payload,b'RESET\n')
        self.assertGreater(sock.timeout,0)
        self.assertLessEqual(sock.timeout,2.)

    def test_no_measurement_fallback_while_attached(self):
        def forbidden(after):
            raise AssertionError('read-only source used while attached')
        s = relay.Session(observer=forbidden)
        s.phase = 'connecting'
        self.assertNotIn('q', s.view(0))
        s.phase, s.latest, s.received = 'connected', sample(), time.monotonic() - 1
        self.assertNotIn('q', s.view(0))

    def test_press_release_and_range(self):
        s = relay.Session(observer=lambda _: {})
        s.proc, s.phase, s.latest = PipeProcess(), 'connected', sample()
        s.received = time.monotonic()
        obj = dict(op='start', generation=s.generation, id='a'*32, seq=1,
                   t=100000, frame=2, axis=5, sign=-1, speed=1)
        self.assertEqual(s.apply(dict(op='stop', generation=s.generation, id='c'*32)),0)
        with self.assertRaises(ValueError):
            s.apply(dict(obj, id='c'*32))
        self.assertEqual(s.proc.stdin.getvalue(),b'')
        for k, v in [('speed', 41), ('speed', 0), ('axis', 6), ('frame', 3), ('sign', 0)]:
            with self.assertRaises(ValueError):
                s.apply(dict(obj, **{k: v}))
        s.apply(obj)
        self.assertEqual(len(s.proc.stdin.getvalue()), 64)
        self.assertEqual(COMMAND.unpack(s.proc.stdin.getvalue())[7:12], (1, 2, 5, -1, 1))
        with self.assertRaises(ValueError):
            s.apply(dict(obj, id='b'*32))
        # A release tombstone rejects a later start request with that same input id.
        self.assertEqual(s.apply(dict(op='stop', generation=s.generation, id='a'*32)),1)
        self.assertEqual(COMMAND.unpack(s.proc.stdin.getvalue()[64:])[7], 3)
        with self.assertRaises(ValueError):
            s.apply(obj)
        self.assertIsNone(s.owner)

    def test_explicit_enter_only_and_no_command_written(self):
        p = PipeProcess()
        calls = []
        def spawn(*a, **kw):
            calls.append((a, kw))
            return p
        s = relay.Session(spawn=spawn, observer=lambda _: {})
        with patch('threading.Thread.start'):
            s.enter(s.generation)
            self.assertEqual(len(calls), 1)
            self.assertEqual(p.stdin.getvalue(), b'')
            self.assertIn('--session', calls[0][0][0][-1])
            self.assertNotIn('sudo', calls[0][0][0][-1])
            with self.assertRaises(ValueError):
                s.enter(s.generation)
            s.disconnect()
        self.assertEqual(s.phase, 'disconnected')

    def test_legacy_and_wire_unchanged(self):
        self.assertEqual(ipc_link.SAMPLE.size, 104)
        self.assertEqual(ipc_link.CMD.size, 64)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for pid, name in [(1, 'axis_speed_jog'), (2, 'test.out'), (3, 'estun_teach_co')]:
                (root / str(pid)).mkdir()
                (root / str(pid) / 'comm').write_text(name)
            self.assertEqual(ipc_link.legacy(root), [2])
            (root / '3' / 'comm').write_text('estun_teach_con')
            self.assertEqual(ipc_link.legacy(root), [2, 3])

    def test_http_contract_and_assets(self):
        gripper_calls=[]
        def gripper_run(args,**kwargs):
            gripper_calls.append(args)
            return types.SimpleNamespace(returncode=0,stdout=b'{"ok":true,"command":"close","output":255}')
        observation=types.SimpleNamespace(view=lambda:({'q':[0.]*6,'t':100,'age_ms':0,
            'controller':{'ready':True,'locked':False,'session':False,'state':0,'reason':0}},''))
        s = relay.Session(observer=lambda _: {},observation=observation,gripper_run=gripper_run)
        entered = []
        def enter(g):
            entered.append(g)
        s.enter = enter
        server = relay.http.server.ThreadingHTTPServer(('127.0.0.1', 0), relay.Web)
        server.session = s
        server.vision=types.SimpleNamespace(state={'calibration':dict(
            id='a'*20,name='probe',vision_offsets_deg=[0,1,2,3,4,0])})
        address = server.server_address
        origin = 'http://127.0.0.1:' + str(address[1])
        with patch.object(relay, 'ADDRESS', address), patch.object(relay, 'ORIGIN', origin):
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            def req(path, method='GET', data=None, headers=None):
                h = http.client.HTTPConnection(*address, timeout=2)
                base = {'X-Axis-Key': relay.KEY}
                if method == 'POST':
                    base.update(Origin=origin, **{'Content-Type': 'application/json'})
                base.update(headers or {})
                h.request(method, path, body=None if data is None else json.dumps(data), headers=base)
                r = h.getresponse()
                status, body = r.status, r.read()
                h.close()
                return status, body
            try:
                for path in ['/', '/program', '/jog', *relay.ASSETS]:
                    self.assertEqual(req(path)[0], 200, path)
                self.assertIn(b'joint_calibration',req('/calibration')[1])
                self.assertNotIn(b'joint_calibration',req('/jog')[1])
                server.vision.state['calibration']={}
                # An installed robot frame overrides the camera profile on this PC.
                with patch.object(relay, 'ROBOT_FRAME', None):
                    self.assertNotIn(b'joint_calibration',req('/calibration')[1])
                self.assertEqual(req('/teach')[0],302)
                self.assertEqual(relay.page('teach'),relay.page('jog'))
                for retired in ('/model_jog.js','/point_target.js','/program_drag.js'):
                    self.assertEqual(req(retired)[0],404)
                self.assertEqual(entered, [])
                status, raw = req('/api/state')
                self.assertEqual(status, 200)
                self.assertFalse(json.loads(raw)['live'])
                self.assertEqual(gripper_calls,[])
                self.assertEqual(req('/api/gripper')[0],404)
                for headers in [{'Origin': 'https://evil.invalid'}, {'X-Axis-Key': 'wrong'}, {'Host': 'localhost'}]:
                    self.assertEqual(req('/api/state', headers=headers)[0], 403)
                    self.assertEqual(req('/api/session/enter', 'POST', {'generation': s.generation}, headers)[0], 403)
                    for route in ('/api/session/observe', '/api/point/plan', '/api/point/hold'):
                        self.assertEqual(req(route, 'POST', {}, headers)[0], 403)
                    self.assertEqual(req('/api/gripper','POST',{'generation':s.generation,'command':'open'},headers)[0],403)
                for data in [{'generation':s.generation,'command':'write 7'},
                             {'generation':s.generation,'command':'open','output':255},
                             {'generation':'old','command':'open'}, {'command':'open'}]:
                    self.assertEqual(req('/api/gripper','POST',data)[0],409)
                self.assertEqual(gripper_calls,[])
                code,raw=req('/api/gripper','POST',{'generation':s.generation,'command':'open'})
                self.assertEqual(code,200)
                self.assertEqual(json.loads(raw),{'ok':True,'command':'open','output':255})
                self.assertEqual(gripper_calls,[relay.GRIPPER_SSH['close']])
                self.assertEqual(entered, [])
                self.assertEqual(req('/api/session/enter', 'POST', {'generation': s.generation})[0], 200)
                self.assertEqual(entered, [s.generation])
                self.assertEqual(req('/api/hold', 'POST', {'op': 'start'})[0], 409)
                self.assertEqual(req('/api/reset', 'POST', {})[0], 404)
                self.assertEqual(req('/api/session/leave', 'POST', {'generation': s.generation})[0], 200)
            finally:
                server.shutdown()
                server.server_close()
                thread.join()


if __name__ == '__main__':
    unittest.main()
