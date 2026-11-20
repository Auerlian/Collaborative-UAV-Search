import unittest,json
from pathlib import Path
import numpy as np
from target_mapping.tracking import associate
C=json.loads((Path(__file__).parents[1]/'config.json').read_text())
class Tracks(unittest.TestCase):
 def test_stable_bearing_when_bbox_moves(self):
  tracks={4:{'bbox':[10,10,30,50],'ray':np.array([1.,0,0])}}
  self.assertEqual(associate([[35,10,55,50]],[np.array([1.,0,0])],tracks,C),[('matched',4)])
 def test_ambiguous_neighbors_never_merged(self):
  tracks={4:{'bbox':[10,10,30,50],'ray':np.array([1.,0,0])},5:{'bbox':[12,10,32,50],'ray':np.array([1.,0,0])}}
  self.assertEqual(associate([[11,10,31,50]],[np.array([1.,0,0])],tracks,C),[('ambiguous',None)])
 def test_same_track_cannot_claim_two_detections(self):
  tracks={4:{'bbox':[10,10,30,50],'ray':np.array([1.,0,0])}}
  self.assertEqual(associate([[10,10,30,50],[11,10,31,50]],[np.array([1.,0,0])]*2,tracks,C),[('ambiguous',None)]*2)
if __name__=='__main__':unittest.main()
