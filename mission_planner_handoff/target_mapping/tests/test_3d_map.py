import unittest
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
from target_mapping.map_3d import build,pose,ceiling_lamp_proxy_ids
import xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[2]
class Map3DTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  cfg=yaml.safe_load((ROOT/'target_mapping/config/3d_map_config.yaml').read_text());cls.items,cls.omitted=build(cfg,Path('/tmp/map_test_assets'))
 def test_whole_scene_and_no_people_truth(self):
  self.assertGreater(len(self.items),200);self.assertEqual(len({x['name'] for x in self.items if x['category']=='furniture'}),50);self.assertFalse(any(x['name'].startswith('human_') for x in self.items))
 def test_floor_and_wall_real_dimensions(self):
  floor=next(x for x in self.items if x['name']=='floor');wall=next(x for x in self.items if x['name']=='south_wall');np.testing.assert_allclose(floor['world_xyz_m'],[0,0,-.05]);np.testing.assert_allclose(floor['scale'],[20.1,15.1,.1]);np.testing.assert_allclose(wall['scale'],[20.1,.1,2.5]);np.testing.assert_allclose(wall['world_xyz_m'],[0,-7.5,1.25])
 def test_included_bed_and_mesh_transform(self):
  bed=next(x for x in self.items if x['name']=='room_1_bed_0');np.testing.assert_allclose(bed['world_xyz_m'],[-8.896,2.41467,.388813],atol=1e-6);np.testing.assert_allclose(bed['scale'],[.0425444,1.52334,.777627]);sofa=next(x for x in self.items if x['name']=='room_0_sofa_0');np.testing.assert_allclose(Rotation.from_quat(sofa['world_quaternion_xyzw']).apply([1,0,0]),[0,1,0],atol=1e-6);self.assertEqual(sofa['mesh_source_uri'],'package://assets/fuel_18/meshes/Sofa.obj')
 def test_composed_rotations_and_translation(self):
  parent=ET.fromstring('<model><pose>1 2 3 0 0 1.5707963267948966</pose></model>');child=ET.fromstring('<link><pose>2 0 1 0 0 0</pose></link>');np.testing.assert_allclose((pose(parent)@pose(child))[:3,3],[1,4,4],atol=1e-10)
 def test_unverified_relative_frame_rejected(self):
  m=ET.fromstring('<model><pose relative_to="unknown">1 2 3 0 0 0</pose></model>')
  with self.assertRaises(ValueError):pose(m)
 def test_ceiling_lamp_display_filter_preserves_planning_geometry(self):
  from mission_planner.region_map import RegionMap
  from mission_planner.waypoint_geometry import Clearance
  cfg = yaml.safe_load((ROOT/'target_mapping/config/3d_map_config.yaml').read_text())
  self.assertFalse(cfg['show_ceiling_lamp_collision_boxes'])
  ids = ceiling_lamp_proxy_ids(cfg,self.items)
  self.assertEqual(len(ids), 11)
  self.assertTrue({75,78,80,84} <= ids)
  room = RegionMap()
  self.assertEqual(int(room.free.sum()), 267)
  safety = Clearance(room)
  lamp = next(r for r in self.items if r['id'] == 75)
  center = np.array(lamp['world_xyz_m'])
  np.testing.assert_allclose(center,[-5.837,-5.409,2.025])
  self.assertFalse(safety.reachable(center+[0.85,0,0], [center])[0])
  self.assertFalse(safety.reachable(center-[0.85,0,0], [center+[0.85,0,0]])[0])
if __name__=='__main__':unittest.main()
