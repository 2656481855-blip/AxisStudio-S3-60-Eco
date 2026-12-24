"""Offline ownership/observation/reset races. All process and socket I/O is fake."""
import io
import copy
import json
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from relay import Session


class Pipe(io.BytesIO):
    released=False
    def close(self):self.released=True


class StatusResetTests(unittest.TestCase):
    def setUp(self):
        denied=Mock(side_effect=AssertionError('external operation forbidden'))
        self.observed={'q':[0.]*6,'t':110000,'age_ms':0,
            'controller':dict(locked=True,session=True,pid=123,state=5,reason=8,
                              communication_ready=True,ready=True)}
        self.observation=SimpleNamespace(view=lambda:(copy.deepcopy(self.observed),''))
        self.s=Session(observation=self.observation,spawn=denied,observer=denied,
            reset_run=denied,gripper_run=denied,power_run=denied)
        self.pipe=Pipe()
        self.proc=SimpleNamespace(stdin=self.pipe,stdout=io.BytesIO(),poll=lambda:None,wait=lambda timeout=None:0)
        self.s.proc=self.proc;self.s.phase='connected';self.s.received=time.monotonic()
        self.s._owner_pid=123;self.s._owner_sample=90000
        self.s.latest=dict(protocol='AxisJog/1',q=[0.]*6,xyz=[0.]*3,t=100000,token=0,
            state=1,reason=0,stationary=True,rate=0.)

    def test_newer_same_controller_lock_has_priority(self):
        view=self.s.view(0)
        self.assertEqual((view['state'],view['reason']),(5,8))
        self.assertTrue(view['controller']['locked']);self.assertFalse(view['gripper_ready'])
        with self.assertRaisesRegex(ValueError,'被拒绝'):
            self.s.apply(dict(op='start',generation=self.s.generation,id='a'*32,seq=1,t=100000,
                              frame=0,axis=0,sign=1,speed=1))
        self.assertEqual(self.pipe.getvalue(),b'')
        self.s.latest['point_move']=True
        with self.assertRaisesRegex(ValueError,'已锁定'):
            self.s._point_feedback(self.s.generation)

    def test_stale_or_other_process_fault_never_overrides_owner(self):
        for change in ({'t':99999},{'age_ms':300},{'controller':dict(self.observed['controller'],pid=124)}):
            original=self.observed.copy();self.observed.update(change)
            self.assertEqual(self.s.view(0)['state'],1)
            self.observed.clear();self.observed.update(original)
        self.s._owner_pid=None
        self.assertEqual(self.s.view(0)['state'],1,'unbound old connection cannot claim observer PID')

    def test_terminal_fault_releases_owner_without_command_and_keeps_reason(self):
        idle=self.s.latest.copy();fault=dict(idle,t=120000,state=5,reason=8,stationary=False)
        self.proc.stdout=io.BytesIO(b''.join((json.dumps(x)+'\n').encode() for x in (idle,fault)))
        self.s.reader(self.proc)
        self.assertIsNone(self.s.proc);self.assertTrue(self.pipe.released)
        self.assertEqual(self.pipe.getvalue(),b'');self.assertIn('原因码 8',self.s.message)

    def test_explicit_reset_releases_only_stable_fault_then_resets_once(self):
        s=self.s;original=s.generation
        def progress(_):
            self.observed['t']+=50000
            if s.proc is None:self.observed['controller']['session']=False
        def reset(command,**_):
            self.assertIsNone(s.proc);self.assertTrue(s.reset_pending)
            self.assertTrue(command[-1].endswith('--reset 123'))
            self.assertFalse(self.observed['controller']['session'])
            return SimpleNamespace(returncode=0,stdout=b'{"ok":true}')
        s.reset_run=Mock(side_effect=reset)
        with patch.object(s.lock,'wait',side_effect=progress):result=s.reset_fault(original)
        self.assertTrue(result['ok']);self.assertEqual(result['generation'],s.generation)
        self.assertNotEqual(original,s.generation);self.assertEqual(s.reset_run.call_count,1)
        self.assertEqual(self.pipe.getvalue(),b'');self.assertTrue(self.pipe.released)
        self.assertIsNone(s.proc);self.assertFalse(s.reset_pending)

    def test_changed_generation_or_controller_cancels_reset(self):
        s=self.s;s.reset_run=Mock()
        def changed(_):s.generation='replacement'
        with patch.object(s.lock,'wait',side_effect=changed):
            with self.assertRaisesRegex(ValueError,'会话已变化'):s.reset_fault(s.generation)
        s.reset_run.assert_not_called();self.assertFalse(s.reset_pending)
        self.assertFalse(self.pipe.released)

    def test_controller_replacement_after_release_is_not_reset(self):
        s=self.s;s.reset_run=Mock()
        def progress(_):
            self.observed['t']+=50000
            if s.proc is None:self.observed['controller'].update(pid=124,session=False)
        with patch.object(s.lock,'wait',side_effect=progress):
            with self.assertRaisesRegex(ValueError,'控制器已变化'):s.reset_fault(s.generation)
        s.reset_run.assert_not_called();self.assertFalse(s.reset_pending)

    def test_power_operation_and_external_session_block_reset(self):
        s=self.s;s.reset_run=Mock();s.power_pending=True
        with self.assertRaises(ValueError):s.reset_fault(s.generation)
        s.power_pending=False;s.proc=None
        with self.assertRaisesRegex(ValueError,'其他点动会话'):s.reset_fault(s.generation)
        s.reset_run.assert_not_called()

    def test_unlocked_rejection_can_be_explicitly_reset_without_motion(self):
        s=self.s;s.proc=None;s.latest=None;s.phase='error'
        self.observed['controller'].update(locked=False,session=False,reason=14)
        view=s.view(0)
        self.assertEqual((view['state'],view['reason']),(5,14))
        self.assertFalse(view['controller']['locked'])
        s.reset_run=Mock(return_value=SimpleNamespace(returncode=0,stdout=b'{"ok":true}'))
        before=s.generation
        result=s.reset_fault(before)
        self.assertEqual(result,dict(ok=True,generation=s.generation))
        self.assertNotEqual(before,s.generation)
        s.reset_run.assert_called_once()
        self.assertTrue(s.reset_run.call_args[0][0][-1].endswith('--reset 123'))
        self.assertEqual(self.pipe.getvalue(),b'')
        s.spawn.assert_not_called()

    def test_fault_parser_accepts_new_geometry_reason_and_does_not_autoreset(self):
        self.observed['controller'].update(locked=False,reason=14)
        fault=dict(self.s.latest,t=120000,state=5,reason=14,stationary=False)
        self.proc.stdout=io.BytesIO((json.dumps(fault)+'\n').encode())
        self.s.reader(self.proc)
        self.assertIsNone(self.s.proc)
        self.assertIn('点动被拒绝',self.s.message)
        self.assertIn('模型几何',self.s.message)
        self.assertNotIn('锁定',self.s.message)
        self.s.reset_run.assert_not_called()
        self.assertEqual(self.pipe.getvalue(),b'')

    def test_running_or_owned_fault_is_not_disconnected_for_reset(self):
        s=self.s
        for state,owner in ((2,None),(3,None),(4,None),(1,'active-press')):
            s.latest['state']=state;s.owner=owner
            with self.assertRaisesRegex(ValueError,'仍有运动'):
                s.reset_fault(s.generation)
            self.assertIs(s.proc,self.proc)
            self.assertFalse(self.pipe.released)
        s.reset_run.assert_not_called()

    def test_stale_or_healthy_observation_does_not_reset(self):
        s=self.s;s.proc=None
        self.observed['controller'].update(locked=False,session=False,state=1,reason=4)
        with self.assertRaisesRegex(ValueError,'新鲜故障或拒绝'):
            s.reset_fault(s.generation)
        self.observed['controller'].update(state=5,reason=12)
        self.observed['age_ms']=300
        with self.assertRaisesRegex(ValueError,'新鲜故障或拒绝'):
            s.reset_fault(s.generation)
        s.reset_run.assert_not_called()


if __name__=='__main__':unittest.main()
