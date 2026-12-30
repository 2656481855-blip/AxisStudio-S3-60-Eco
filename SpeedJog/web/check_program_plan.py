"""Planner-input tests with mocked native output. No WSL, robot or network I/O."""
import copy
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.append(str(Path(__file__).resolve().parents[2]/'AxisJog'))
import program_plan


START=[1.2728684877732976,0.10538927039181521,1.324101056623849,
       0.33238247495481066,1.3806306464568927,1.4696614569262523]


class ProgramPlanTests(unittest.TestCase):
    def setUp(self):
        self.start=START.copy()
        self.goal=[math.degrees(v) for v in self.start];self.goal[0]+=1.
        self.point={'id':'p_goal','name':'P_GOAL','q':self.goal.copy()}
        self.block={'type':'MoveJ','target':'p_goal','via':'','speed':10}
        self.native_inputs=[]
        self.file_patch=patch.object(program_plan.Path,'is_file',return_value=True)
        self.file_patch.start();self.addCleanup(self.file_patch.stop)
        self.native_patch=patch.object(program_plan.subprocess,'run',side_effect=self.native)
        self.run=self.native_patch.start();self.addCleanup(self.native_patch.stop)

    def native(self,command,**options):
        # A format-valid response is enough for these Python validation tests;
        # native geometry/dynamics are covered by the separate C++ tests.
        lines=options['input'].decode('ascii').splitlines();self.native_inputs.append(lines)
        q0=list(map(float,lines[1].split()));q1=list(map(float,lines[3].split()))
        def node(t,q):return ' '.join(map(str,[t,*q,*([0.]*9),0]))
        output='2\n'+node(0,q0)+'\n'+node(40000,q1)+'\n'
        return SimpleNamespace(returncode=0,stdout=output.encode('ascii'),stderr=b'')

    def plan(self,points=None,block=None,start=None):
        return program_plan.plan(self.start if start is None else start,
            [self.block if block is None else block],[self.point] if points is None else points)

    def test_measured_radian_start_and_degree_book_are_not_double_converted(self):
        result=self.plan();self.assertEqual(len(result),2);self.assertEqual(self.run.call_count,1)
        lines=self.native_inputs[0]
        self.assertEqual(lines[0],'1');self.assertEqual(lines[2],'0 10')
        for got,expected in zip(map(float,lines[1].split()),START):self.assertAlmostEqual(got,expected,places=14)
        for got,expected in zip(map(float,lines[3].split()),map(math.radians,self.goal)):
            self.assertAlmostEqual(got,expected,places=14)
        self.assertEqual(result[-1]['t_us'],40000)

    def test_unreferenced_out_of_range_point_does_not_block_program(self):
        unused={'id':'p_unused','name':'OLD_UNUSED','q':[1000.,0,0,0,0,0]}
        points=[self.point,unused];original=copy.deepcopy(points)
        result=self.plan(points)
        self.assertEqual(len(result),2);self.assertEqual(points,original)
        self.assertEqual(self.run.call_count,1)
        self.assertNotIn('1000',self.native_inputs[0][3])

    def test_referenced_target_range_error_names_point_axis_actual_and_limit(self):
        point=copy.deepcopy(self.point);point['name']='P_BAD';point['q'][2]=114592.
        with self.assertRaises(ValueError) as caught:self.plan([point])
        text=str(caught.exception)
        for word in ('P_BAD','J3','114592','114591','°'):self.assertIn(word,text)
        self.run.assert_not_called()

    def test_independent_speed_bounds(self):
        via={'id':'p_via','name':'P_ARC_VIA','q':[20.,10.,30.,-20.,40.,50.]}
        for kind,limit in [('MoveJ',20),('MoveL',40),('MoveC',40)]:
            block=dict(self.block,type=kind,via='p_via' if kind=='MoveC' else '',speed=limit)
            self.plan([self.point,via],block)
            self.assertEqual(float(self.native_inputs[-1][2].split()[1]),limit)
            with self.assertRaises(ValueError):self.plan([self.point,via],dict(block,speed=limit+.1))

    def test_movec_via_range_is_validated_with_its_name(self):
        via={'id':'p_via','name':'P_ARC_VIA','q':[114592.,0,0,0,0,0]}
        block=dict(self.block,type='MoveC',via='p_via',speed=20)
        with self.assertRaises(ValueError) as caught:self.plan([self.point,via],block)
        text=str(caught.exception)
        for word in ('P_ARC_VIA','J1','114592','114591','°'):self.assertIn(word,text)
        self.run.assert_not_called()

    def test_valid_movec_via_is_sent_in_radians_after_target(self):
        via={'id':'p_via','name':'P_ARC_VIA','q':[20.,10.,30.,-20.,40.,50.]}
        self.plan([self.point,via],dict(self.block,type='MoveC',via='p_via',speed=20))
        lines=self.native_inputs[0];self.assertEqual(lines[2],'2 20')
        self.assertEqual(len(lines),5)
        for got,expected in zip(map(float,lines[4].split()),map(math.radians,via['q'])):
            self.assertAlmostEqual(got,expected,places=14)

    def test_start_range_error_has_current_pose_context(self):
        start=self.start.copy();start[2]=math.radians(114592.)
        with self.assertRaises(ValueError) as caught:self.plan(start=start)
        text=str(caught.exception)
        self.assertRegex(text,'实测|当前|起点|起始')
        for word in ('J3','114592','114591','°'):self.assertIn(word,text)
        self.run.assert_not_called()

    def test_all_book_ids_shapes_and_finite_values_still_validated(self):
        unused={'id':'p_unused','name':'UNUSED','q':[0.]*6}
        bad_points=[dict(unused,id='invalid'),dict(unused,id='p_goal'),dict(unused,q=[0.]*5),
                    dict(unused,q=[True,0,0,0,0,0]),dict(unused,q=[math.nan,0,0,0,0,0]),
                    dict(unused,q=[math.inf,0,0,0,0,0]),dict(unused,q=['0',0,0,0,0,0])]
        for bad in bad_points:
            with self.subTest(point=bad),self.assertRaises(ValueError):self.plan([self.point,bad])
        self.run.assert_not_called()

    def test_missing_target_and_movec_via_are_rejected_before_native(self):
        for block in (dict(self.block,target='p_missing'),dict(self.block,type='MoveC',via='p_missing')):
            with self.subTest(block=block),self.assertRaises(ValueError):self.plan(block=block)
        self.run.assert_not_called()


if __name__=='__main__':unittest.main()
