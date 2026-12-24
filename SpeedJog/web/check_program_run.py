"""Offline program ownership, upload ACK, cancellation and byte framing."""
from io import BytesIO
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock,patch
from relay import Session
from program_run import COMMAND,BEGIN_TYPE,COMMIT_TYPE,PROGRAM_TYPE,NODE,ProgramPlan

class ProgramTests(unittest.TestCase):
    def test_block_speed_is_independent_of_override(self):
        with self.assertRaises(ValueError):self.s.plan_program(dict(self.req,speed_scale=.5))
        result=self.s.plan_program(self.req)
        self.assertAlmostEqual(result['duration'],.04)
        self.assertEqual(result['frames'][-1]['q'],[.0001]*6)
        self.assertEqual(len(result['frames']),2)

    def test_vision_uploads_reviewed_nodes_without_replanning(self):
        nodes=self.many_nodes()
        p=self.s.plan_program_nodes(self.s.generation,[0.]*6,nodes)
        self.s.program_planner.assert_not_called()
        self.assertEqual(p['frames'][-1]['q'],nodes[-1]['q'])

    def test_vision_changed_start_never_uploads(self):
        with self.assertRaises(ValueError):
            self.s.plan_program_nodes(self.s.generation,[.01]*6,self.many_nodes())
        self.assertEqual(self.wire.getvalue(),b'')

    def setUp(self):
        denied=Mock(side_effect=AssertionError('external process or observation forbidden in offline test'))
        self.s=s=Session(spawn=denied,observer=denied,reset_run=denied,gripper_run=denied,power_run=denied)
        class Sink(BytesIO):
            closed_by_session=False
            def close(inner):
                # Retain written bytes for assertions after a simulated disconnect.
                inner.closed_by_session=True
            def write(inner,data):
                if inner.closed_by_session:raise OSError('closed offline pipe')
                result=super(Sink,inner).write(data)
                # The upload fixture acknowledges only a complete final commit.
                if len(data)>=64:
                    packet=COMMAND.unpack(data[-64:])
                    if packet[:4]==(60,COMMIT_TYPE,2,0):s._program_ack=(packet[4],packet[5])
                return result
        self.wire=Sink()
        s.proc=SimpleNamespace(stdin=self.wire,poll=lambda:None,wait=lambda timeout=None:0)
        s.phase='connected';s.received=time.monotonic()
        s.latest=dict(t=100000,token=0,state=1,stationary=True,q=[0.]*6,point_move=True,program_move=True)
        s.program_planner=Mock(return_value=[dict(t_us=0,q=[0.]*6,v=[0.]*6,block=0),
            dict(t_us=40000,q=[.0001]*6,v=[0.]*6,block=0)])
        self.req=dict(generation=s.generation,blocks=[],points=[])
        s.validate_segment=Mock(return_value=True)
        self.point_req=dict(generation=s.generation,target=[.01,0,0,0,0,0],speed=1)

    def many_nodes(self):
        return [dict(t_us=i*40000,q=[i*.00001]*6,v=[0.]*6,block=0) for i in range(10)]

    def frames(self):
        data=self.wire.getvalue();offset=0;result=[]
        while offset<len(data):
            size=int.from_bytes(data[offset:offset+4],'little',signed=True)+4
            self.assertIn(size,(64,136));result.append(data[offset:offset+size]);offset+=size
        self.assertEqual(offset,len(data));return result

    def test_upload_requires_commit_then_hold_and_stop(self):
        s=self.s;p=s.plan_program(self.req);before=len(self.wire.getvalue())
        self.assertEqual(before,64+2*136+64)
        self.assertEqual(p['frames'][0]['q'],[0.]*6)
        command=dict(generation=s.generation,plan=p['plan'],id='a'*32,seq=1,t=100000,op='start')
        s.apply_program(command)
        packet=COMMAND.unpack(self.wire.getvalue()[-64:]);self.assertEqual(packet[:4],(60,PROGRAM_TYPE,2,0))
        self.assertEqual(packet[4:7],(1,1,100000))
        s.latest.update(state=2,stationary=False,token=1,t=110000)
        s.apply_program(dict(command,seq=2,t=110000,op='keep'))
        with self.assertRaises(ValueError):s.apply_program(dict(command,seq=3,t=110000,op='keep'))
        s.apply(dict(generation=s.generation,id='a'*32,op='stop'))
        self.assertIsNone(s.owner);self.assertIsNone(s._held_program)
        with self.assertRaises(ValueError):s.apply_program(dict(command,seq=3,t=120000,op='keep'))

    def test_changed_start_and_expired_gesture_do_not_execute(self):
        s=self.s;p=s.plan_program(self.req);count=len(self.wire.getvalue())
        command=dict(generation=s.generation,plan=p['plan'],id='a'*32,seq=1,t=100000,op='start')
        s.latest['q'][0]=.01
        with self.assertRaises(ValueError):s.apply_program(command)
        s.latest['q'][0]=0
        s.apply(dict(generation=s.generation,id='a'*32,op='stop'))
        with self.assertRaises(ValueError):s.apply_program(command)
        self.assertEqual(len(self.wire.getvalue()),count)

    def test_cancellation_during_planning_never_uploads(self):
        def cancel(*args):
            self.s._validating_point=None
            return [dict(t_us=0,q=[0.]*6,v=[0.]*6,block=0)]
        self.s.program_planner=cancel
        with self.assertRaises(ValueError):self.s.plan_program(self.req)
        self.assertEqual(self.wire.getvalue(),b'')

    def test_missing_capability_and_foreign_generation(self):
        self.s.latest['program_move']=False
        with self.assertRaises(ValueError):self.s.plan_program(self.req)
        self.s.latest['program_move']=True
        with self.assertRaises(ValueError):self.s.plan_program(dict(self.req,generation='old'))
        self.s.program_planner.assert_not_called()

    def test_parallel_point_plan_cannot_replace_program_upload(self):
        s=self.s;s.program_planner=Mock(return_value=self.many_nodes())
        raced=False
        def race(_):
            nonlocal raced
            if raced:return
            raced=True
            attempt=s._validating_point
            with self.assertRaises(ValueError):s.plan_point(self.point_req)
            self.assertIs(s._validating_point,attempt)
        with patch('program_run.time.sleep',side_effect=race):p=s.plan_program(self.req)
        self.assertTrue(raced);self.assertEqual(s._pending_program.key,p['plan'])
        self.assertIsNone(s._pending_point)
        self.assertEqual(sum(COMMAND.unpack(x)[1]==BEGIN_TYPE for x in self.frames() if len(x)==64),1)

    def test_parallel_program_plan_cannot_replace_point_validation(self):
        s=self.s
        def race(*_):
            attempt=s._validating_point
            with self.assertRaises(ValueError):s.plan_program(self.req)
            self.assertIs(s._validating_point,attempt)
            return True
        s.validate_segment=race
        p=s.plan_point(self.point_req)
        self.assertEqual(s._pending_point.key,p['plan']);self.assertEqual(self.wire.getvalue(),b'')

    def test_partial_upload_cancel_retires_its_draft_connection(self):
        s=self.s;s.program_planner=Mock(return_value=self.many_nodes())
        def cancel(_):s._validating_point=None
        with patch('program_run.time.sleep',side_effect=cancel):
            with self.assertRaises(ValueError):s.plan_program(self.req)
        self.assertGreater(len(self.wire.getvalue()),0)
        self.assertTrue(self.wire.closed_by_session,'incomplete controller draft cannot remain in reusable session')
        self.assertIsNone(s.proc);self.assertIsNone(s._pending_program)
        self.assertTrue(all(int.from_bytes(x[4:8],'little')!=PROGRAM_TYPE for x in self.frames()))

    def test_late_upload_ack_failure_must_not_disconnect_replacement(self):
        s=self.s
        replacement=SimpleNamespace(stdin=BytesIO(),poll=lambda:None,wait=lambda timeout=None:0)
        def replace(_):
            s.disconnect('offline simulated connection change')
            s.proc=replacement;s.phase='connected';s._program_ack=None
        with patch('program_run.time.sleep',side_effect=replace):
            with self.assertRaises(ValueError):s.plan_program(self.req)
        self.assertIs(s.proc,replacement,'old upload failure must only retire its own connection')
        self.assertFalse(replacement.stdin.closed)

    def test_gripper_excluded_while_planning_or_uploading(self):
        s=self.s
        s.observation=SimpleNamespace(view=lambda:({'q':[0.]*6,
            'controller':dict(ready=True,locked=False,state=1,session=True)},''))
        self.assertTrue(s.gripper_ready())
        s._validating_point=object()
        self.assertFalse(s.gripper_ready())
        with self.assertRaises(ValueError):s.gripper_command(s.generation,'open')
        s.gripper_run.assert_not_called()

    def test_new_point_plan_invalidates_older_program_key(self):
        s=self.s;old=s.plan_program(self.req)
        s.plan_point(self.point_req)
        self.assertIsNone(s._pending_program)
        size=len(self.wire.getvalue())
        with self.assertRaises(ValueError):
            s.apply_program(dict(generation=s.generation,plan=old['plan'],id='a'*32,seq=1,t=100000,op='start'))
        self.assertEqual(len(self.wire.getvalue()),size)

    def test_client_release_while_planning_never_auto_starts(self):
        s=self.s;nodes=s.program_planner.return_value
        def released(*_):
            s.apply(dict(generation=s.generation,id='a'*32,op='stop'))
            return nodes
        s.program_planner=released
        try:s.plan_program(self.req)
        except ValueError:pass  # A server cancellation may reject the plan entirely.
        self.assertIsNone(s.owner)
        self.assertTrue(all(int.from_bytes(x[4:8],'little')!=PROGRAM_TYPE for x in self.frames()))

if __name__=='__main__':unittest.main()
