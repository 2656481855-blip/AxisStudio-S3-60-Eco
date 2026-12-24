"""Offline lifecycle tests. Only an injected memory driver; no SSH or EtherCAT."""
from dataclasses import replace
import secrets
import time
import unittest
import os
import stat
import tempfile
from types import SimpleNamespace
from unittest.mock import patch
from pathlib import Path
from power_supervisor import Feedback, InstalledDriver, Supervisor, publish
from ipc_link import power_snapshot

class Driver:
    def __init__(self):
        self.f=Feedback(sampled_us=time.monotonic_ns()//1000)
        self.trace=[]
        self.refuse=False
    def feedback(self):return self.f
    def start(self):
        self.trace.append('start')
        self.f=Feedback(101,'101:7',time.monotonic_ns()//1000,[True]*6,True,False,True,True)
        return 101
    def start_alive(self,pid):return self.f.pid==pid
    def disable_and_exit(self,old):
        self.trace.append('disable')
        if self.refuse:raise ValueError('partial disable')
        self.trace.extend(['six_disabled','exit'])
        self.f=Feedback(sampled_us=time.monotonic_ns()//1000)

class Lifecycle(unittest.TestCase):
    def setUp(self):self.driver=Driver();self.manager=Supervisor(self.driver,timeout=.1)
    def request(self,action):return dict(protocol='AxisPower/2',revision=self.manager.revision,
        request=secrets.token_hex(16),owner=secrets.token_hex(16),action=action)
    def test_offline_does_not_claim_power(self):
        status=power_snapshot(self.manager.snapshot())
        self.assertTrue(status['can_on']);self.assertIsNone(status['axes_enabled'])
        self.assertFalse(status['disabled_confirmed']);self.assertEqual(self.driver.trace,[])
    def test_default_budget_accepts_delayed_bus_startup_once(self):
        manager=Supervisor(self.driver);self.assertEqual(manager.timeout,95.)
        ticks=[0.]
        def feedback():
            return replace(self.driver.f,ready=False) if self.driver.f.pid and ticks[0]<35. else self.driver.f
        def advance(delay):ticks[0]+=delay
        request=dict(self.request('on'),revision=manager.revision)
        with patch.object(self.driver,'feedback',side_effect=feedback), \
             patch('power_supervisor.time.monotonic',side_effect=lambda:ticks[0]), \
             patch('power_supervisor.time.sleep',side_effect=advance):
            self.assertTrue(manager.handle(request)['ok'])
        self.assertGreaterEqual(ticks[0],35.);self.assertEqual(self.driver.trace,['start'])
    def test_explicit_startup_failure_returns_without_waiting_full_budget(self):
        manager=Supervisor(self.driver)
        def feedback():
            return replace(self.driver.f,ready=False,available=False,startup_phase=7,startup_issue=1,startup_failed_from=5) if self.driver.f.pid else self.driver.f
        request=dict(self.request('on'),revision=manager.revision)
        with patch.object(self.driver,'feedback',side_effect=feedback),patch('power_supervisor.time.sleep') as sleep:
            with self.assertRaisesRegex(ValueError,'上电未完成.*阶段 5.*原因码 1'):
                manager.handle(request)
        sleep.assert_not_called();self.assertEqual(self.driver.trace,['start'])
    def test_order_replay_and_receipt(self):
        request=self.request('on');self.manager.handle(request)
        with self.assertRaises(ValueError):self.manager.handle(request)
        self.manager.handle(self.request('off'))
        self.assertEqual(self.driver.trace,['start','disable','six_disabled','exit'])
        self.assertTrue(power_snapshot(self.manager.snapshot())['disabled_confirmed'])
    def test_manual_instance_and_software_fault_can_disable(self):
        self.driver.start();self.driver.trace.clear()
        self.manager.snapshot()
        self.assertEqual(self.manager.owner,'')
        self.manager.handle(self.request('off'))
        self.assertEqual(self.driver.trace,['disable','six_disabled','exit'])
    def test_active_session_refused(self):
        self.driver.start();self.driver.f=replace(self.driver.f,session=True)
        self.manager.snapshot()
        with self.assertRaises(ValueError):self.manager.handle(self.request('off'))
        self.assertEqual(self.driver.trace,['start'])
    def test_motion_and_unknown_refused(self):
        for fields in (dict(stationary=False),dict(idle=False),dict(available=False),dict(power_phase=6)):
            self.driver.start();self.driver.f=replace(self.driver.f,**fields)
            self.manager.snapshot()
            with self.assertRaises(ValueError):self.manager.handle(self.request('off'))
    def test_disable_failure_never_exits(self):
        self.driver.start();self.manager.snapshot();self.driver.refuse=True
        request=self.request('off')
        with self.assertRaises(ValueError):self.manager.handle(request)
        self.assertEqual(self.driver.trace,['start','disable'])
        self.assertFalse(self.manager.disabled_confirmed)
        with self.assertRaises(ValueError):self.manager.handle(request)
    def test_exit_transition_waits_for_same_instance_without_repeating_disable(self):
        self.driver.start();self.manager.snapshot();old=self.driver.f
        leaving=replace(old,axes_enabled=[False]*6,power_phase=5)
        missing_exe=replace(leaving,instance='',available=False,error='exe disappeared')
        with patch.object(self.driver,'feedback',side_effect=[old,leaving,missing_exe,Feedback()]), \
             patch('power_supervisor.time.sleep') as sleep:
            self.assertTrue(self.manager.handle(self.request('off'))['ok'])
        self.assertEqual(sleep.call_count,2)
        self.assertEqual(self.driver.trace,['start','disable','six_disabled','exit'])
        self.assertTrue(self.manager.disabled_confirmed);self.assertEqual(self.manager.error,'')
    def test_exit_transition_rejects_other_instance_and_ambiguous_scan(self):
        for changed in (Feedback(pid=102,instance='102:7'),Feedback(pid=101,instance='101:8'),
                        Feedback(available=False,error='multiple controller processes')):
            with self.subTest(changed=changed):
                driver=Driver();driver.start();manager=Supervisor(driver)
                manager.snapshot();old=driver.f
                request=dict(self.request('off'),revision=manager.revision)
                with patch.object(driver,'feedback',side_effect=[old,changed]), \
                     patch('power_supervisor.time.sleep') as sleep:
                    with self.assertRaisesRegex(ValueError,'another controller|multiple controller'):
                        manager.handle(request)
                sleep.assert_not_called();self.assertFalse(manager.disabled_confirmed)
                self.assertEqual(driver.trace,['start','disable','six_disabled','exit'])
    def test_exit_transition_timeout_does_not_repeat_or_kill(self):
        self.driver.start();self.manager.snapshot();old=self.driver.f
        ticks=[0.]
        def advance(delay):ticks[0]+=delay
        with patch.object(self.driver,'feedback',return_value=old), \
             patch('power_supervisor.time.monotonic',side_effect=lambda:ticks[0]), \
             patch('power_supervisor.time.sleep',side_effect=advance):
            with self.assertRaisesRegex(TimeoutError,'exit unconfirmed'):
                self.manager.handle(self.request('off'))
        self.assertEqual(self.driver.trace,['start','disable','six_disabled','exit'])
        self.assertFalse(self.manager.disabled_confirmed)
    def test_request_rejects_paths_and_commands(self):
        for field in ('pid','command','path','speed'):
            with self.assertRaises(ValueError):self.manager.handle(dict(self.request('on'),**{field:'untrusted'}))
        self.assertEqual(self.driver.trace,[])
    def test_external_instance_invalidates_previous_disable(self):
        self.driver.start();self.manager.snapshot();self.manager.handle(self.request('off'))
        self.assertTrue(self.manager.snapshot()['disabled_confirmed'])
        self.driver.start();self.manager.snapshot()
        self.driver.f=Feedback(sampled_us=time.monotonic_ns()//1000)
        self.assertFalse(self.manager.snapshot()['disabled_confirmed'])
    def test_temporary_unknown_keeps_same_instance_owner(self):
        self.manager.handle(self.request('on'))
        fresh=self.driver.f
        before=self.manager.snapshot()
        for instance in (fresh.instance,''):
            self.driver.f=replace(fresh,instance=instance,available=False,error='feedback expired')
            unknown=self.manager.snapshot()
            self.assertEqual(unknown['state'],'unknown')
            self.assertFalse(unknown['can_on']);self.assertFalse(unknown['can_off'])
            self.assertEqual((unknown['revision'],unknown['owner']),(before['revision'],before['owner']))
            with self.assertRaises(ValueError):self.manager.handle(self.request('off'))
            self.driver.f=fresh
            restored=self.manager.snapshot()
            self.assertEqual((restored['revision'],restored['owner']),(before['revision'],before['owner']))
        self.assertEqual(self.driver.trace,['start'])
    def test_changed_instance_invalidates_owner_even_with_expired_feedback(self):
        self.manager.handle(self.request('on'))
        before=self.manager.snapshot()
        self.driver.f=replace(self.driver.f,instance='101:8',available=False,error='feedback expired')
        unknown=self.manager.snapshot()
        self.assertEqual(unknown['state'],'unknown')
        self.assertNotEqual(unknown['revision'],before['revision'])
        self.assertEqual(unknown['owner'],'')
        self.driver.f=replace(self.driver.f,available=True,error='')
        self.assertEqual(self.manager.snapshot()['revision'],unknown['revision'])
    def test_ambiguous_process_scan_does_not_claim_offline(self):
        self.manager.handle(self.request('on'))
        before=self.manager.snapshot()
        self.driver.f=Feedback(available=False,error='multiple controller processes')
        unknown=self.manager.snapshot()
        self.assertEqual(unknown['state'],'unknown')
        self.assertFalse(unknown['can_on']);self.assertFalse(unknown['can_off'])
        self.assertEqual((unknown['revision'],unknown['owner']),(before['revision'],before['owner']))
        self.driver.f=Feedback()
        offline=self.manager.snapshot()
        self.assertEqual(offline['state'],'offline')
        self.assertNotEqual(offline['revision'],before['revision'])
        self.assertEqual(offline['owner'],'')
    @unittest.skipUnless(os.name=='posix','Linux deployment permissions')
    def test_status_readable_with_service_umask(self):
        with tempfile.TemporaryDirectory() as folder:
            before=os.umask(0o027)
            try:publish(self.manager,Path(folder))
            finally:os.umask(before)
            self.assertEqual(stat.S_IMODE((Path(folder)/'power.json').stat().st_mode),0o644)

class DriverFeedback(unittest.TestCase):
    def setUp(self):
        self.driver=InstalledDriver(1000)
        self.clock_us=1000000
        self.record=dict(pid=101,communication_ready=True,sampled_us=1010000,
            actual=[0]*6,drive_states=[0x237]*6,session=False,state=1,ready=True)
    def feedback(self,record=None):
        record=self.record if record is None else record
        def read(_):
            self.clock_us=1020000
            return record
        with patch.object(self.driver,'_processes',return_value=[101]), \
             patch.object(self.driver,'_instance',return_value='101:7'), \
             patch('power_supervisor.read_json',side_effect=read), \
             patch('power_supervisor.Path.lstat',return_value=SimpleNamespace(st_mode=stat.S_IFSOCK|0o660,st_uid=0)), \
             patch('power_supervisor.time.monotonic_ns',side_effect=lambda:self.clock_us*1000):
            return self.driver.feedback()
    def test_sample_published_during_read_is_current(self):
        # The sample is newer than the entry clock, but older than the read end.
        feedback=self.feedback()
        self.assertTrue(feedback.available)
        self.assertEqual(feedback.sampled_us,1010000)
        self.assertEqual(feedback.instance,'101:7')
    def test_expired_and_future_samples_remain_unknown(self):
        for sample in (770000,1020001):
            with self.subTest(sample=sample):
                self.driver.anchor=('101:7',[0]*6)
                feedback=self.feedback(dict(self.record,sampled_us=sample))
                self.assertFalse(feedback.available)
                self.assertEqual(feedback.instance,'101:7')
                self.assertIsNone(self.driver.anchor)
                self.assertIn('not current',feedback.error)
    def test_current_feedback_restores_identity_but_restarts_quiet_window(self):
        self.driver.anchor=('101:7',[0]*6)
        self.driver.quiet_since=0.
        self.assertFalse(self.feedback(dict(self.record,sampled_us=770000)).available)
        recovered=self.feedback()
        self.assertTrue(recovered.available)
        self.assertFalse(recovered.stationary)
    def test_process_scan_excludes_dead_states_but_keeps_other_controller(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            for pid,state,name in ((101,'Z','axis_speed_jog'),(102,'S','axis_speed_jog'),
                                   (103,'X','test.out'),(104,'R','test.out'),(105,'R','unrelated')):
                entry=root/str(pid);entry.mkdir()
                (entry/'comm').write_text(name)
                (entry/'stat').write_text(str(pid)+' ('+name+') '+state+' 0 0')
            vanished=root/'106';vanished.mkdir();(vanished/'comm').write_text('axis_speed_jog')
            entries=list(root.iterdir())
            with patch('power_supervisor.Path.iterdir',return_value=iter(entries)):
                self.assertEqual(sorted(self.driver._processes()),[102,104])

if __name__=='__main__':unittest.main()
