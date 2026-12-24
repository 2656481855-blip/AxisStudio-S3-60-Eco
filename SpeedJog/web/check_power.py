"""Offline web relay to lifecycle protocol; no controller process or network."""
import json
import subprocess
import time
import types
import unittest
import relay
from check_supervisor import Driver
from power_supervisor import Supervisor

class Observe:
    def __init__(self,driver,manager):self.driver,self.manager=driver,manager
    def power(self):return self.manager.snapshot()
    def view(self):
        f=self.driver.feedback()
        if not f.pid:return {},''
        return dict(q=[0.]*6,controller=dict(pid=f.pid,state=5,session=f.session,
            communication_ready=True,ready=f.ready,locked=True)),''

class Power(unittest.TestCase):
    def setUp(self):
        self.driver=Driver();self.manager=Supervisor(self.driver)
        self.timeouts=[]
        def run(command,**kwargs):
            self.timeouts.append(kwargs['timeout'])
            result=self.manager.handle(json.loads(kwargs['input']))
            return subprocess.CompletedProcess(command,0,stdout=json.dumps(result).encode())
        self.session=relay.Session(observation=Observe(self.driver,self.manager),power_run=run)
    def body(self):return dict(generation=self.session.generation,revision=self.session.power_view()['revision'])
    def test_on_off(self):
        self.assertTrue(self.session.power_view()['can_on'])
        self.assertEqual(self.session.power_action('on',self.body()),dict(ok=True,state='running'))
        self.assertTrue(self.session.power_view()['can_off'])
        self.assertEqual(self.session.power_action('off',self.body()),dict(ok=True,state='offline'))
        self.assertTrue(self.session.power_view()['disabled_confirmed'])
        self.assertEqual(self.timeouts,[110,110])
    def test_manual_instance_with_lock(self):
        self.driver.start()
        self.assertTrue(self.session.power_view()['can_off'])
        self.session.power_action('off',self.body())
        self.assertEqual(self.driver.trace,['start','disable','six_disabled','exit'])
    def test_owned_idle_session_disconnects_before_disable(self):
        self.driver.start();self.driver.f=types.SimpleNamespace(**{**vars(self.driver.f),'session':True})
        def close():self.driver.f.session=False;self.driver.trace.append('session_release')
        self.session.proc=types.SimpleNamespace(stdin=types.SimpleNamespace(close=close),poll=lambda:None,wait=lambda timeout:0)
        self.session.phase='connected'
        self.session.latest=dict(state=5,stationary=True,token=0)
        self.session.received=time.monotonic()
        self.assertTrue(self.session.power_view()['can_off'])
        self.session.power_action('off',self.body())
        self.assertEqual(self.driver.trace,['start','session_release','disable','six_disabled','exit'])
    def test_no_command_fields_or_replay(self):
        body=self.body()
        with self.assertRaises(ValueError):self.session.power_action('on',dict(body,pid=123))
        self.session.power_action('on',body)
        with self.assertRaises(ValueError):self.session.power_action('on',body)

if __name__=='__main__':unittest.main()
