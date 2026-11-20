import unittest
import numpy as np
from keybord_control.capture_gui import PoseSample,match_pose
class PoseSync(unittest.TestCase):
 def sample(self,t,x,frame='map'):
  return PoseSample(int(t*1e9),np.array([x,0,0.]),np.array([0.,0.,0.,1.]),frame,'drone_0',0.)
 def test_bracket_interpolation(self):
  m=match_pose([self.sample(1,0),self.sample(1.1,1)],int(1.05e9),.075);self.assertEqual(m.details['method'],'bracket_position_linear_quaternion_slerp');self.assertAlmostEqual(m.position[0],.5)
 def test_stale_rejected(self):self.assertIsNone(match_pose([self.sample(1,0)],int(1.2e9),.075))
 def test_different_frames_never_interpolated(self):
  m=match_pose([self.sample(1,0),self.sample(1.1,1,'other')],int(1.05e9),.075);self.assertNotEqual(m.details['method'],'bracket_position_linear_quaternion_slerp')
if __name__=='__main__':unittest.main()
