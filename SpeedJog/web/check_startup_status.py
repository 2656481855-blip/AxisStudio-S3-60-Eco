"""Startup telemetry and timeout contracts; all I/O is injected or mocked."""
import json
import stat
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
import ipc_link
import relay
from check_supervisor import Driver
from power_supervisor import Supervisor


class StartupStatus(unittest.TestCase):
    def data(self,**extra):
        return dict(version=1,pid=101,sampled_us=980000,updated_us=990000,actual=[0]*6,
                    drive_states=[64]*6,modes=[8]*6,displays=[8]*6,communication_ready=True,
                    initialized=False,ready=False,locked=False,session=False,state=0,reason=0,**extra)
    def read(self,data,now=1000000):
        raw=json.dumps(data).encode()
        info=SimpleNamespace(st_mode=stat.S_IFREG|0o644,st_uid=0,st_size=len(raw))
        with patch.object(ipc_link.os,'O_NOFOLLOW',0,create=True),patch.object(ipc_link.os,'O_CLOEXEC',0,create=True), \
             patch.object(ipc_link.os,'open',return_value=99),patch.object(ipc_link.os,'fstat',return_value=info), \
             patch.object(ipc_link.os,'read',return_value=raw),patch.object(ipc_link.os,'close'):
            return ipc_link.read_observation(now_us=now)
    def test_optional_complete_fields_and_legacy_snapshot(self):
        self.assertEqual(ipc_link.startup_status(self.read(self.data())),{})
        meta=dict(startup_phase=7,startup_issue=1,startup_failed_from=5)
        self.assertEqual(ipc_link.startup_status(self.read(self.data(**meta))),meta)
        self.assertEqual(ipc_link.startup_status(self.read(self.data(**meta),now=1400000)),{})
    def test_optional_fields_reject_partial_wrong_type_and_out_of_range(self):
        valid=dict(startup_phase=7,startup_issue=1,startup_failed_from=5)
        for bad in ({'startup_phase':7},dict(valid,startup_phase=8),dict(valid,startup_issue=True),
                    dict(valid,startup_issue=7),dict(valid,startup_failed_from=-1),dict(valid,startup_failed_from=1.)):
            with self.subTest(bad=bad),self.assertRaises(ValueError):self.read(self.data(**bad))
    def test_wait_bus_status_survives_without_fresh_joint_measurements(self):
        raw=self.data(startup_phase=0,startup_issue=0,startup_failed_from=0)
        raw['communication_ready']=False;raw['sampled_us']=1
        observation=relay.Observation(spawn=Mock(side_effect=AssertionError('no process')))
        observation.latest=self.read(raw);observation.received=time.monotonic()
        view,message=observation.view()
        self.assertNotIn('q',view);self.assertEqual(view['controller']['startup_phase'],0)
        self.assertIn('等待总线',message)
        observation.received=time.monotonic()-.4
        self.assertNotIn('controller',observation.view()[0])
    def test_blocked_startup_is_not_software_resettable(self):
        controller=dict(pid=101,communication_ready=True,initialized=False,ready=False,locked=True,
                        session=False,state=5,reason=7,startup_phase=7,startup_issue=1,startup_failed_from=5)
        observation=SimpleNamespace(view=lambda:({'q':[0.]*6,'t':1000000,'age_ms':0,'controller':controller},''))
        run=Mock(side_effect=AssertionError('reset must not run'))
        session=relay.Session(observation=observation,reset_run=run)
        with self.assertRaisesRegex(ValueError,'上电未完成.*六轴使能确认.*阶段超时.*下电'):
            session.reset_fault(session.generation)
        run.assert_not_called()
    def test_confirmed_startup_interruption_is_not_labeled_incomplete_startup(self):
        controller=dict(initialized=False,startup_phase=7,startup_issue=2,startup_failed_from=6)
        message=relay.startup_message(controller)
        self.assertTrue(message.startswith('运行就绪已中断：通信或反馈异常。'))
        self.assertNotIn('上电未完成',message)
        self.assertNotIn('使能完成',message)
        self.assertIn('下电并结束进程',message)
        self.assertIn('重新上电',message)

    def test_supported_feedback_recovery_uses_existing_reset_without_power(self):
        controller=dict(pid=101,communication_ready=True,initialized=False,ready=False,locked=True,
                        session=False,state=5,reason=7,startup_phase=7,startup_issue=2,startup_failed_from=6,
                        runtime_reset_supported=True,startup_recoverable=True)
        observation=SimpleNamespace(view=lambda:({'q':[0.]*6,'t':1000000,'age_ms':0,'controller':controller},''))
        reset=Mock(return_value=SimpleNamespace(returncode=0,stdout=b'{"ok":true}'))
        power=Mock(side_effect=AssertionError('reset must not power-cycle'))
        session=relay.Session(observation=observation,reset_run=reset,power_run=power,
                              spawn=Mock(side_effect=AssertionError('reset must not start motion')))
        self.assertIn('复位恢复',relay.startup_message(controller))
        self.assertNotIn('下电并结束进程',relay.startup_message(controller))
        result=session.reset_fault(session.generation)
        self.assertTrue(result['ok']);reset.assert_called_once();power.assert_not_called()
        session.spawn.assert_not_called()
        self.assertTrue(reset.call_args.args[0][-1].endswith('--reset 101'))

    def test_runtime_recovery_capability_cannot_override_other_startup_faults(self):
        valid=dict(initialized=False,startup_phase=7,startup_issue=2,startup_failed_from=6,
                   runtime_reset_supported=True,startup_recoverable=True)
        for change in ({'runtime_reset_supported':False},{'startup_recoverable':False},
                       {'startup_issue':3},{'startup_failed_from':5}):
            self.assertFalse(relay.runtime_reset_available(dict(valid,**change)))

    def test_runtime_capability_validation_staleness_and_observer_forwarding(self):
        fields=dict(runtime_reset_supported=True,startup_recoverable=True,
                    runtime_feedback_us=900000,runtime_feedback_age_us=4,
                    runtime_feedback_period_us=4000,runtime_feedback_complete_flags=0)
        data=self.data(startup_phase=7,startup_issue=2,startup_failed_from=6,**fields)
        self.assertEqual(ipc_link.runtime_reset_status(self.read(data)),fields)
        self.assertEqual(ipc_link.runtime_reset_status(self.read(data,now=1400000)),{})
        observation=relay.Observation(spawn=Mock(side_effect=AssertionError('no process')))
        observation.latest=self.read(data);observation.received=time.monotonic()
        view,_=observation.view()
        self.assertEqual(ipc_link.runtime_reset_status(view['controller']),fields)
        for bad in ({'runtime_reset_supported':True},dict(fields,startup_recoverable=1),
                    dict(fields,runtime_feedback_period_us=-1),dict(fields,runtime_feedback_complete_flags=32),
                    dict(fields,runtime_feedback_us=True)):
            with self.subTest(bad=bad),self.assertRaises(ValueError):ipc_link.runtime_reset_status(bad)
    def test_power_socket_budget_exceeds_controller_startup_budget(self):
        manager=Supervisor(Driver());status=manager.snapshot()
        req=dict(protocol='AxisPower/2',action='on',owner='a'*32,revision=status['revision'],request='b'*32)
        class Socket:
            def __init__(self):self.sent=[]
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def settimeout(self,value):self.timeout=value
            def connect(self,_):pass
            def getsockopt(self,*args):return ipc_link.struct.pack('3i',123,0,0)
            def send(self,payload):self.sent.append(payload);return len(payload)
            def recv(self,_):return json.dumps(dict(ok=True,request=req['request'],revision='c'*32)).encode()
        sock=Socket()
        with patch.object(ipc_link,'read_power',return_value=status),patch.object(ipc_link,'legacy',return_value=[]), \
             patch.object(ipc_link.socket,'AF_UNIX',1,create=True),patch.object(ipc_link.socket,'SO_PEERCRED',17,create=True), \
             patch.object(ipc_link.socket,'SOCK_SEQPACKET',5,create=True),patch.object(ipc_link.socket,'socket',return_value=sock):
            self.assertTrue(ipc_link.power_request(req)['ok'])
        self.assertEqual(sock.timeout,105);self.assertGreater(sock.timeout,manager.timeout)
        self.assertEqual(len(sock.sent),1)


if __name__=='__main__':unittest.main()
