import json
import time
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from mission_planner.observation_map import Observation
from mission_planner.region_map import FRAME, ROOT, RegionMap
from mission_planner.rviz_visualizer import Layers, QOS


@pytest.fixture(scope='module')
def grid():
    m = RegionMap()
    return m


def make_layers(m, *, live=True):
    n = Mock()
    n.create_publisher.side_effect = lambda *args: Mock()
    layers = Layers(n,m,live=live)
    decision = dict(state='SEARCHING', run_id='run_a', selected=None)
    layers.display(Observation(m),decision,'LIVE' if live else 'REPLAY')
    return layers,n


def status(m, **overrides):
    start = [*m.spawn[:2], 1.]
    packet = dict(run_id='run_a', room_session_id='room_a', frame_id=FRAME, region_id=m.region,
                  map_source='sdf_debug', source_world_sha256=m.sha, pose_source='gazebo_ground_truth', state='SEARCHING',
                  start_xyz=start, goal=dict(id=4,xyz=[start[0]+.05,start[1],1.05]),
                  checked_count=54, eligible=267, remaining_counts={'UNREACHABLE':7,'UNOBSERVABLE':1},
                  detection_records=12, confirmed_targets=0, waypoints_completed=3, elapsed_s=17.2)
    return {**packet, **overrides}


def payload(layers):
    # The previous marker gets cleared even when there is no longer an active leg.
    markers = layers.pubs['auto_room/leg'].publish.call_args.args[0].markers
    assert markers[0].action == Marker.DELETEALL
    return markers[1:]


def publish(layers, packet):
    layers.on_room_status(String(data=json.dumps(packet)))


def test_active_segment_and_summary(grid):
    layers,node = make_layers(grid)
    assert node.create_subscription.call_args.args[1:] == (
        '/mission_planner/auto_room/status',layers.on_room_status,QOS)
    packet = status(grid)
    publish(layers,packet)
    leg, = payload(layers)
    assert leg.type==Marker.LINE_STRIP and leg.header.frame_id==FRAME
    assert [(p.x,p.y,p.z) for p in leg.points] == [tuple(packet['start_xyz']),tuple(packet['goal']['xyz'])]
    assert leg.lifetime.sec > 0
    labels = '\n'.join(layers.room_lines(packet,False))
    for label in ('SEARCHING','54/267 (20.2%)','213','Unreachable  7','Unobservable  1',
                  '3D tracks  0','YOLO boxes  12','17 s','#4'):
        assert label in labels

    for phase in ('OBSERVING','REPLANNING','PAUSED','FAILED','DEFERRED'):
        publish(layers,{**packet,'state':phase})
        assert not payload(layers)
    assert 'ROOM SEARCH DEFERRED' in layers.room_lines({**packet,'state':'DEFERRED'},False)[0]


def test_stale_route_and_completion_ack(grid):
    layers,_=make_layers(grid)
    packet=status(grid)
    publish(layers,packet)
    layers.room_received = time.monotonic()-grid.cfg['auto_room']['status_stale_s']-1.
    layers.expire_room_status()
    assert layers.stale_shown and not payload(layers)
    terminal = {**packet,'state':'SEARCH_COMPLETE','zero_confirmed':False}
    assert 'ROOM SEARCH COMPLETE' not in layers.room_lines(terminal,False)[0]
    terminal.update(zero_confirmed=True,manual_control_ready=True)
    publish(layers,terminal)
    assert not payload(layers) and 'COVERAGE COMPLETE' in layers.room_lines(terminal,False)[0]


def test_run_room_frame_and_replay_isolation(grid):
    layers,_=make_layers(grid)
    for override in ({'run_id':'old'},{'region_id':-1},{'frame_id':'map'},{'map_source':'other'},
                     {'source_world_sha256':'old'},{'pose_source':'SLAM'}):
        publish(layers,status(grid,**override))
        assert not payload(layers) and layers.room_status is None
    publish(layers,status(grid,goal={'id':3,'xyz':[100,100,1]}))
    assert not payload(layers)
    replay,n=make_layers(grid,live=False)
    n.create_subscription.assert_not_called()
    publish(replay,status(grid))
    assert not payload(replay)
    assert replay.legend_context[0]=='REPLAY'


def test_completed_frame_clears_previously_drawn_recommendation(grid):
    layers, _ = make_layers(grid)
    observation = Observation(grid)
    decision = dict(run_id='run_a', state='SEARCHING',
                    selected=dict(xyz=[*grid.spawn[:2], 1.0], yaw_rad=0.))
    layers.display(observation, decision, 'LIVE')
    pub = layers.pubs['next_viewpoint'].publish
    drawn = pub.call_args.args[0].markers[-1]
    assert drawn.action == Marker.ADD and drawn.type == Marker.ARROW
    layers.display(observation, {**decision, 'state':'SEARCH_COMPLETE', 'selected':None}, 'LIVE')
    removed, = pub.call_args.args[0].markers
    assert removed.action == Marker.DELETEALL and removed.ns in ('', drawn.ns)


def test_room_switch_clears_dynamic_markers_and_keeps_publishers(grid):
    layers,n=make_layers(grid)
    publish(layers,status(grid))
    assert payload(layers)
    count=n.create_publisher.call_count
    other=grid.for_region(1)
    layers.set_map(other)
    assert layers.room_status is None and not payload(layers)
    assert n.create_publisher.call_count==count
    assert n.create_subscription.call_count==1
    markers=layers.pubs['regions'].publish.call_args.args[0].markers
    assert np.allclose([markers[-1].points[0].x, markers[-1].points[0].y],other.regions[1]['bounds'][0])
    displays=yaml.safe_load((ROOT/'target_mapping/rviz/target_mapping_3d.rviz').read_text())['Visualization Manager']['Displays']
    display,=[d for d in displays if d.get('Topic',{}).get('Value')=='/mission_planner/auto_room/leg']
    assert display['Enabled'] and display['Topic']['Durability Policy']=='Transient Local'
