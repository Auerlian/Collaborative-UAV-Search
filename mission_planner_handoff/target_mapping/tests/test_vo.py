import unittest,json
from pathlib import Path
import cv2,numpy as np
from target_mapping.vo import TwoView
C=json.loads((Path(__file__).parents[1]/'config.json').read_text());K=np.array([[467.742729,0,320],[0,467.742691,240],[0,0,1.]])
class VOTests(unittest.TestCase):
 def test_low_texture_and_stationary_not_metric(self):
  v=TwoView(C);im=np.zeros((480,640,3),np.uint8);v.process(im,K,[]);r,_=v.process(im,K,[]);self.assertNotEqual(r['state'],'TWO_VIEW_ONLY');self.assertFalse(r['scale_known']);self.assertIsNone(r['t_direction'])
 def test_pure_rotation_does_not_claim_translation(self):
  rng=np.random.default_rng(5);im=np.zeros((480,640,3),np.uint8)
  for point in rng.integers([8,8],[632,472],(400,2)):cv2.circle(im,tuple(point),2,(255,255,255),-1)
  a=.08;rot=np.array([[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]])
  moved=cv2.warpPerspective(im,K@rot@np.linalg.inv(K),(640,480));v=TwoView(C);v.process(im,K,[]);r,_=v.process(moved,K,[])
  self.assertNotEqual(r['state'],'TWO_VIEW_ONLY',r);self.assertIsNone(r['t_direction'])
 def test_synthetic_parallax_direction_is_not_metric(self):
  rng=np.random.default_rng(4);p=np.column_stack([rng.uniform(-2,2,500),rng.uniform(-1.4,1.4,500),rng.uniform(3,9,500)])
  images=[]
  for x in (0,.12):
   q=p-np.array([x,0,0]);uv=(K@q.T).T;uv=uv[:,:2]/uv[:,2:];im=np.zeros((480,640,3),np.uint8)
   for i,(u,v) in enumerate(uv):
    if 5<u<635 and 5<v<475:cv2.circle(im,(int(u),int(v)),2,(220,220,220),-1)
   images.append(im)
  vo=TwoView(C);vo.process(images[0],K,[]);r,preview=vo.process(images[1],K,[])
  self.assertEqual(r['state'],'TWO_VIEW_ONLY',r);self.assertFalse(r['scale_known']);self.assertAlmostEqual(np.linalg.norm(r['t_direction']),1.,places=5);self.assertIsNotNone(preview)
if __name__=='__main__':unittest.main()
