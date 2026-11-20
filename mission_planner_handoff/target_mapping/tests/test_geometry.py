import unittest
import numpy as np
from target_mapping.geometry import BASE_R_OPTICAL,camera_pose,project,triangulate,plane_intersection
C={'min_baseline_m':0.15,'min_parallax_deg':2.0,'max_reprojection_error_px':2.0}
K=np.array([[467.742729,0,320],[0,467.742691,240],[0,0,1]])
class GeometryTests(unittest.TestCase):
 def test_axis_and_offset(self):
  c,r=camera_pose([1,2,3],[0,0,0,1]);np.testing.assert_allclose(c,[1.2,2,2.98]);np.testing.assert_allclose(r[:,2],[1,0,0]);np.testing.assert_allclose(np.linalg.det(r),1)
 def test_projection_triangulation(self):
  c1,r=camera_pose([0,0,1],[0,0,0,1]);c2,_=camera_pose([0,0.5,1],[0,0,0,1]);p=np.array([4,.2,.8]);a=project(p,c1,r,K);b=project(p,c2,r,K);out=triangulate(a,b,c1,r,c2,r,K,C);np.testing.assert_allclose(out['point_xyz_m'],p,atol=1e-6)
 def test_plane_must_be_explicit(self):
  c,r=camera_pose([0,0,1],[0,0,0,1]);p=[320,350]
  with self.assertRaises(ValueError):plane_intersection(p,c,r,K,0)
  ground=plane_intersection(p,c,r,K,0,True);bed=plane_intersection(p,c,r,K,.5,True);self.assertNotAlmostEqual(ground[0],bed[0]);self.assertAlmostEqual(ground[2],0);self.assertAlmostEqual(bed[2],.5)
 def test_pure_rotation_no_baseline(self):
  c,r=camera_pose([0,0,1],[0,0,0,1]);p=project([4,0,1],c,r,K)
  with self.assertRaises(ValueError):triangulate(p,p,c,r,c,r,K,C)
 def test_weak_parallax(self):
  c,r=camera_pose([0,0,1],[0,0,0,1]);c2=c+np.array([0,.2,0]);p=[100,0,1]
  with self.assertRaises(ValueError):triangulate(project(p,c,r,K),project(p,c2,r,K),c,r,c2,r,K,C)
if __name__=='__main__':unittest.main()
