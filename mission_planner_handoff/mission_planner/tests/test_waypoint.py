import json
import math
import time
from types import SimpleNamespace
from scipy.spatial.transform import Rotation
from unittest.mock import Mock
import numpy as np
import pytest
import yaml
from keybord_control.supervisor import FlightSupervisor
from mission_planner.region_map import ROOT,RegionMap,FRAME
from mission_planner.waypoint_geometry import Clearance,errors,track,validate_view,SOURCE
from mission_planner.waypoint_executor import Executor

@pytest.fixture(scope='module')
def grid():
    return RegionMap()

def test_default_layer_selection():
    displays=yaml.safe_load((ROOT/'target_mapping/rviz/target_mapping_3d.rviz').read_text())['Visualization Manager']['Displays']
    by_name={d['Name']:d for d in displays}
    for name in ('Observation','Occupancy','Search Priority'):
        d=by_name[name]
        assert d['Enabled']==(name=='Observation')
        assert [s['Enabled'] for s in d['Displays']]==[False,True,False]
    assert all(by_name[k]['Enabled'] for k in ('Current Room','Next Viewpoint','Map Key','Target Bearings','Detected Humans'))

def test_static_sweep_interior():
    c=Clearance.__new__(Clearance);c.room=np.array([[0,0],[9,9]])
    c.margin=np.array([.48,.48,.14]);c.ceiling=2.5
    c.boxes=np.array([[[3,2,0],[3.1,6,2.4]]])
    assert c.reachable([1,3,1],[[1,3,1],[5,3,1],[8.8,2,1],[3,1.6,1],[1,4,2.42]]).tolist()==[True,False,False,False,False]
    assert c.reachable([5,3,1],[[5,3,1]])[0]

def test_genuine_room_clearance(grid):
    c=Clearance(grid)
    assert c.reachable([*grid.spawn[:2],1.], [[-7.75,-6.25,1.15]])[0]

def test_body_command():
    out=track(np.zeros(3),Rotation.from_euler("z",math.pi/2),[2,0,.5],math.pi,False)
    assert out==pytest.approx([0,-.15,.0375,0])
    assert abs(track(np.zeros(3),Rotation.identity(),[0,0,2],math.pi,True)[2])==.10
    assert errors(np.zeros(3),math.radians(179),[0,0,0],math.radians(-179))[1]==pytest.approx(math.radians(2))

@pytest.mark.parametrize('field,bad',[('source','REPLAY'),('frame_id','map'),('region_id',1),('run_id','other'),
                                      ('map_source','slam'),('input_launched_sha256','old'),('exposure_monotonic',6),
                                      ('source_world_sha256','other'),('pose_source','unknown')])
def test_live_contract(grid,field,bad):
    packet=dict(source=SOURCE,pose_source='gazebo_ground_truth',frame_id=FRAME,region_id=grid.region,run_id='run_1',
                source_world_sha256=grid.sha,map_source='sdf_debug',input_launched_sha256='sha',exposure_monotonic=9.9,
                stamp_ns=10**10,selected={'xyz':[1,2,1],'yaw_rad':0},state='SEARCHING')
    validate_view(packet,grid,'run_1','sha',10,10**10)
    packet[field]=bad
    with pytest.raises(ValueError):validate_view(packet,grid,'run_1','sha',10,10**10)

def test_live_contract_uses_receipt_age_when_sim_clock_runs_faster():
    grid=SimpleNamespace(region=1,sha='world-hash',map_source='generated_sdf',frame_id='map')
    packet=dict(source=SOURCE,pose_source='gazebo_ground_truth',frame_id='map',region_id=grid.region,run_id='run_1',
                source_world_sha256=grid.sha,map_source=grid.map_source,input_launched_sha256='sha',exposure_monotonic=9.9,
                stamp_ns=10**10,selected={'xyz':[1,2,1],'yaw_rad':0},state='SEARCHING')
    # Fresh wall-clock data may be several simulation seconds behind when the
    # unthrottled simulator runs faster than real time.
    validate_view(packet,grid,'run_1','sha',10,30*10**9)
    with pytest.raises(ValueError,match='future recommendation'):
        validate_view(packet,grid,'run_1','sha',10,9*10**9)
    with pytest.raises(ValueError,match='stale recommendation receipt age'):
        validate_view(packet,grid,'run_1','sha',13,30*10**9)

def test_supervisor_release_invalidates_old_command():
    s=SimpleNamespace(auto_task='a',auto_state='AUTO_NAVIGATING',auto_command=np.ones(4),current_command=np.ones(4),
                      _event=Mock(),run_id='run_a')
    FlightSupervisor._end_auto(s,'manual input')
    assert not s.auto_task and s.auto_state=='IDLE' and s.hard_zero_requested
    assert not s.current_command.any() and not s.auto_command.any()
    FlightSupervisor._on_auto_request(s,SimpleNamespace(data=json.dumps({'task_id':'a'})))
    assert not s.current_command.any()

def test_supervisor_timeout():
    s=SimpleNamespace(hard_zero_requested=False,external_command_fault=False,fatal_error=False,
                      input_data={'focus':True},last_input_at=10,command_timeout=.35,input_blocked_until=0,
                      _pose_fresh=lambda now:True,auto_task='t',_auto_permitted=lambda now:True,
                      auto_deadline=9.,_end_auto=Mock(),_auto_blocker=lambda now:None)
    s._auto_stop_reason=lambda now:FlightSupervisor._auto_stop_reason(s,now)
    command,hard=FlightSupervisor._desired_command(s,10.,True,False)
    assert hard and not command.any()
    # The operator is told why the search stopped (it used to say "AUTO watchdog or flight interlock").
    s._end_auto.assert_called_once_with('search stopped: the planner sent no command in time')

def test_search_stop_names_the_failed_check():
    s=SimpleNamespace(_auto_blocker=lambda now:'click the camera window first')
    assert FlightSupervisor._auto_stop_reason(s,1.)=='search stopped: click the camera window first'

def test_stale_metric_pose():
    now=time.monotonic()
    s=SimpleNamespace(status_time=now,run='run',status={'run_id':'run','flight_state':'FLYING','pose_fresh':True},
                      pose={'stamp':3},pose_time=now-.4)
    with pytest.raises(ValueError,match='odometry'):Executor.fresh(s,now,True)

def test_published_grid_and_legend(grid):
    from mission_planner.rviz_visualizer import Layers,PALETTE
    from mission_planner.observation_map import Observation
    from unittest.mock import MagicMock
    node=MagicMock()
    node.create_publisher.side_effect=lambda *args:Mock()
    layers=Layers(node,grid)
    obs=Observation(grid)
    mid=np.flatnonzero(grid.free & (grid.indices[:,2]==1))
    obs.checked[mid[0]]=True
    obs.occluded[mid[1]]=True
    decision=dict(state='SEARCHING',selected={'xyz':[-7,-6,1],'yaw_rad':0})
    layers.display(obs,decision,'LIVE')
    def markers(topic):
        return layers.pubs[topic].publish.call_args.args[0].markers[1:]
    def rgb(c):return np.array([c.r,c.g,c.b])
    actual=markers('observation/middle')[0]
    assert len(actual.points)==len(mid)
    for c,key in zip(actual.colors[:3],('checked','occluded','unchecked')):
        assert rgb(c)==pytest.approx(PALETTE[key])
    for grid_name in ('observation','search_priority','occupancy'):
        for idx,height in enumerate(('low','middle','high')):
            for marker in markers(grid_name+'/'+height):
                assert all(grid.layers[idx,0]<p.z<grid.layers[idx,1] for p in marker.points)
    for c in markers('search_priority/middle')[0].colors:
        assert c.g>.2
    assert rgb(markers('next_viewpoint')[0].color)==pytest.approx(PALETTE['viewpoint'])
    live=layers.legend.publish.call_args.args[0]
    layers.display(obs,decision,'REPLAY SIMULATED_OBSERVATION')
    replay=layers.legend.publish.call_args.args[0]
    assert live.encoding=='rgb8' and live.data!=replay.data

def test_measured_motion_uses_actual_pose_timestamps():
    from mission_planner.waypoint_executor import trajectory_metrics
    rows=[(10**9,0,0,1,0,.10,.0,'AUTO_NAVIGATING'),
          (2*10**9,.10,0,1,0,0.,0.,'AUTO_ALIGNING'),
          (4*10**9,.10,0,1,0,0.,0.,'AUTO_OBSERVING')]
    assert trajectory_metrics(rows)==pytest.approx(dict(path_length_m=.1,measured_motion_sim_s=1.,trajectory_span_sim_s=3.))

@pytest.mark.parametrize('tilt',[(.25,-.32,1.6),(-.34,.16,-2.6)])
def test_tilted_body_reconstructs_checked_world_direction(tilt):
    orientation=Rotation.from_euler('xyz',tilt)
    delta=np.array([1.2,-.6,.9])
    body=track(np.zeros(3),orientation,delta,0,False)[:3]
    world=orientation.apply(body)
    assert np.allclose(world/world[2],delta/delta[2])
    for velocity in (body,world):
        assert np.linalg.norm(velocity[:2])<=.150001 and abs(velocity[2])<=.100001

def test_short_exposure_stalls_do_not_end_the_search():
    # 2026-11-23 ThinkBook: a 3 s camera stall under load ended a room search at 99.4 % coverage.
    from mission_planner.planner_node import stream_stale
    import yaml
    from pathlib import Path
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config.yaml').read_text())['auto_room']
    limit=cfg['exposure_stream_stale_s']
    assert limit>cfg['input_wait_s']           # the executor's own wait comes first
    assert not stream_stale(100.,96.5,limit)   # a 3.5 s gap no longer ends the search
    assert stream_stale(100.,100.-limit-.1,limit)
