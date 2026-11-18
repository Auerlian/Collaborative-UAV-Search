import json
import unittest
import numpy as np
from mission_planner.region_map import RegionMap, ROOT, FRAME, blocked_segments
from mission_planner.viewpoint_planner import Planner
from mission_planner.observation_map import Observation, pose_time_valid, visibility
from mission_planner.inputs import verify_run
from target_mapping.geometry import camera_pose
from types import SimpleNamespace


def frame(m,stamp=10**9):
    return dict(position=[-7.65,-5.9,1.05],quaternion=[0.,0.,0.,1.],K=m.k.tolist(),stamp=stamp,
        status='COMPLETE',match={'method':'exact_timestamp','matched_stamp_ns':stamp},
        optical_frame='drone_0/camera_optical_frame',age_s=.08,count=0)


class CoverageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m=RegionMap()
        cls.planner=Planner(cls.m)

    def setUp(self):
        self.planner.obs=Observation(self.m)

    def test_coordinates(self):
        self.assertEqual(self.m.index_at([-9.75,-7.25,.6]),(0,0,1))
        self.assertIsNone(self.m.index_at([10.,0,1.]))

    def test_regions_and_openings(self):
        self.assertEqual(set(self.m.regions),set(range(17)))
        self.assertEqual(self.m.regions[3]['type'],'corridor')
        for rid,r in self.m.regions.items():
            for n in r['connected']:self.assertIn(rid,self.m.regions[n]['connected'])

    def test_layers(self):
        g=self.m.occupied.reshape(*self.m.shape,3)
        self.assertTrue(g[0,0].all())
        self.assertTrue(np.any(g[:,:,0] & ~g[:,:,2]))

    def test_entity_isolation(self):
        self.assertFalse(any('human_' in n for r in self.m.regions.values() for n in r['occupied_geometry']))
        self.assertEqual(self.m.furniture_count,50)

    def test_fov_and_occlusion(self):
        # Known optical +Z goes along world X. A thin box blocks only the central ray.
        g=SimpleNamespace(free=np.ones(5,bool),xyz=np.array([[2.,0,0],[2,.8,0],[-2,0,0],[2,3,0],[2,0,2]]),
            cfg=self.m.cfg,cal=self.m.cal,local_boxes=np.array([[[.95,-.1,-.2],[1.05,.1,.2]]]))
        _,rot=camera_pose([0,0,0],[0,0,0,1])
        visible,blocked=visibility(g,np.zeros(3),rot,self.m.k)
        self.assertEqual(list(visible),[1]);self.assertEqual(list(blocked),[0])

    def test_parallel_and_grazing(self):
        b=np.array([[[1,0,0],[2,1,1]]])
        self.assertEqual(list(blocked_segments(np.array([0,0,0]),[[3,0,0],[0,3,0]],b)),[True,False])

    def test_unseen_occluded_and_duplicate(self):
        o=self.planner.obs
        self.assertGreater(o.update(frame(self.m)),0)
        self.assertGreater(o.occluded.sum(),0)
        self.assertFalse(o.checked[o.occluded].any())
        self.assertEqual(o.update(frame(self.m,2*10**9)),0)

    def test_timestamps(self):
        self.assertFalse(pose_time_valid(10**9,{'method':'bounded_nearest_sample','matched_stamp_ns':1}))
        self.assertFalse(pose_time_valid(10**9,{'method':'exact_timestamp','matched_stamp_ns':1}))
        self.assertTrue(pose_time_valid(10**9,{'method':'bracket_position_linear_quaternion_slerp','before_stamp_ns':10**9-20,'after_stamp_ns':10**9+100}))

    def test_failed_or_stale_frame(self):
        for field,value in [('status','DETECTION ERROR'),('age_s',3),('optical_frame','map')]:
            f=frame(self.m);f[field]=value
            with self.assertRaises(ValueError):self.planner.obs.update(f)
        self.assertFalse(self.planner.obs.checked.any())

    def test_zero_and_nonzero_detection_identical(self):
        f=frame(self.m);a=self.planner.obs.update(f)
        other=Observation(self.m);f['count']=9;self.assertEqual(other.update(f),a)
        np.testing.assert_array_equal(other.priority(),self.planner.obs.priority())
        self.assertLess(other.priority()[other.checked].max(),other.priority()[~other.checked].min())
        self.assertTrue(np.all((other.priority()>=0)&(other.priority()<=1)))

    def test_safety_before_utility(self):
        result,rows=self.planner.decide(self.m.spawn,0)
        self.assertGreater(result['unsafe_endpoints_rejected'],0)
        self.assertEqual(result['frame_id'],FRAME)
        self.assertTrue(all(self.m.region_at(v['xyz'])==0 for v in rows))
        self.assertGreater(result['selected']['expected_new_cells'],0)
        obstacle=self.m.local_boxes[0].mean(0)
        blocked,_=self.planner.decide(obstacle,0);self.assertIsNone(blocked['selected'])

    def test_end_conditions(self):
        self.planner.obs.first_stamp=10**9
        d,_=self.planner.decide(self.m.spawn,10**12)
        self.assertEqual(d['state'],'DEFERRED')
        self.planner.obs.checked[self.m.free]=True
        d,_=self.planner.decide(self.m.spawn,10**12)
        self.assertEqual(d['state'],'SEARCH_COMPLETE')

    def test_no_slam_fallback(self):
        with self.assertRaisesRegex(ValueError,'SLAM_MAP_UNAVAILABLE'):
            RegionMap({**self.m.cfg,'map_source':'slam'})

    def test_session_identity(self):
        j=json.loads((ROOT/'raw_photo/session_20261117T220014_121447Z_a1c06775/session.json').read_text())
        self.assertEqual(verify_run(self.m,j),j['world']['launched_file_sha256'])
        j['world']['selection']='ma'
        with self.assertRaises(ValueError):verify_run(self.m,j)

    def test_peer_reservation_is_not_new_gain(self):
        p=self.planner
        p.reserved[:]=True
        try:
            d,_=p.decide(self.m.spawn,0)
            self.assertEqual(d['state'],'DEFERRED')
            self.assertIsNone(d['selected'])
            self.assertEqual(d['reserved_cells'],int(self.m.free.sum()))
        finally:p.reserved[:]=False

    def test_body_margin_at_room_boundary(self):
        d,_=self.planner.decide([-9.98,-5.5,1.05],1)
        self.assertEqual(d['state'],'BLOCKED')

    def test_configurable_resolution(self):
        grid=RegionMap({**self.m.cfg,'resolution_m':.7})
        self.assertIsNotNone(grid.index_at([-7.65,-5.9,1.05]))
        self.assertTrue(grid.free.any())

    def test_synthetic_run_excluded(self):
        with self.assertRaises(ValueError):
            verify_run(self.m,{'world':{},'run_id':'SYNTHETIC_TEST_ONLY'})

if __name__=='__main__': unittest.main()
