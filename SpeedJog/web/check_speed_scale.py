import math,unittest
from hggd_trajectory import scale_nodes,speed_factor,_curve,_limits
class Tests(unittest.TestCase):
 def test_path_and_derivatives_are_preserved(self):
  nodes=[dict(t_us=0,q=[0.]*6,v=[0.]*6,block=0),dict(t_us=1000000,q=[.01]*6,v=[0.]*6,block=0)]
  result=scale_nodes(nodes,.5)
  self.assertEqual(result[-1]['t_us'],2000000)
  self.assertEqual(result[0]['q'],nodes[0]['q']);self.assertEqual(result[-1]['q'],nodes[-1]['q'])
  for node in result:
   u=node['t_us']/2000000
   self.assertAlmostEqual(node['q'][0],.01*(3*u*u-2*u*u*u),places=11)
   self.assertAlmostEqual(node['v'][0],.01*(6*u-6*u*u)/2,places=11)
  self.assertLessEqual(max(b['t_us']-a['t_us'] for a,b in zip(result,result[1:])),50000)
  self.assertLessEqual(_limits(result)[0],math.radians(10))
 def test_double_speed(self):
  nodes=[dict(t_us=0,q=[0.]*6,v=[0.]*6,block=0),dict(t_us=12000000,q=[1.2]*6,v=[0.]*6,block=0)]
  result=scale_nodes(nodes,2.)
  self.assertAlmostEqual(result[-1]['t_us'],6000000,delta=10)
  speed,accel=_limits(result)
  self.assertGreater(speed,math.radians(10))
  self.assertLessEqual(speed,math.radians(20))
  self.assertLessEqual(accel,.20)
 def test_bad_scale_and_capacity(self):
  for v in (0,2.1,True,float('nan'),'0.5'):
   with self.assertRaises(ValueError):speed_factor(v)
  nodes=[dict(t_us=0,q=[0.]*6,v=[0.]*6,block=0),dict(t_us=20000000,q=[.01]*6,v=[0.]*6,block=0)]
  with self.assertRaisesRegex(ValueError,'容量'):scale_nodes(nodes,.1)
if __name__=='__main__':unittest.main()
