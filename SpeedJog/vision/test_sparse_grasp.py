import unittest
from contextlib import nullcontext
from types import SimpleNamespace
import numpy as np
from grasp_worker import Engine
from grasp_geometry import Snapshot,Rejected

class ReachedNetwork(Exception):pass
class Tensor:
 def __init__(self,value):self.value=value
 def cuda(self):return self
class Tests(unittest.TestCase):
 def test_sparse_target_reaches_network_with_repeat_sampling(self):
  for count in (1,50,199,200):
   engine=object.__new__(Engine)
   engine.torch=SimpleNamespace(from_numpy=Tensor,inference_mode=nullcontext)
   target=np.arange(count*3,dtype=np.float32).reshape(count,3)
   rgb=np.zeros((count,3),dtype=np.uint8)
   def network(data):
    sampled=data['point_clouds'].value
    self.assertEqual(sampled.shape,(1,20000,3))
    self.assertTrue(np.isin(sampled[0,:,0],target[:,0]).all())
    raise ReachedNetwork()
   engine.net=network;engine.decode=lambda value:value
   with self.assertRaises(ReachedNetwork):engine.infer(target,rgb,target)
 def test_empty_target_remains_an_input_error(self):
  with self.assertRaisesRegex(Rejected,'没有有效深度点'):
   object.__new__(Engine).infer(np.empty((0,3)),np.empty((0,3)),np.empty((0,3)))
 def test_snapshot_accepts_one_valid_target_point(self):
  mask=np.zeros((20,20),dtype=bool);mask[4,4]=True
  snap=Snapshot(np.zeros((20,20,3),dtype=np.uint8),np.full((20,20),.5,dtype=np.float32),mask,[100,100,10,10])
  self.assertEqual(len(snap.target),1);self.assertEqual(len(snap.scene),400)
if __name__=='__main__':unittest.main()
