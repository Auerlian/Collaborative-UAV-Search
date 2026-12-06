from types import SimpleNamespace
from collections import Counter

import numpy as np
import pytest

from mission_planner.room_search import choose, coverage_partition, room_limits, CATEGORIES
from mission_planner.region_map import RegionMap

@pytest.fixture(scope='module')
def limits():
    return room_limits(RegionMap().cfg)

def setup_view(limits):
    search=SimpleNamespace(limits=limits, start_time=10, attempts=0, no_gain=0,
                           visits=Counter(), disabled_until={}, rejections=[])
    views=[dict(id=i,xyz=[i,0,1],yaw_rad=0,score=3-i,expected_new_cells=1) for i in range(2)]
    packet=dict(state='SEARCHING',checked=[1],eligible=2,remaining={k:[] for k in CATEGORIES},candidates=views)
    packet['remaining']['UNKNOWN']=[2]
    safe=SimpleNamespace(reachable=lambda pos,ends:np.array([v[0]!=0 for v in ends]))
    return search,packet,safe

def test_failed_best_uses_safe_alternative(limits):
    search,p,safe=setup_view(limits)
    goal,state,_=choose(p,search,[0,0,1],safe,20)
    assert state=='SEARCHING' and goal['id']==1 and search.disabled_until[0]>20
    search.visits[1]=limits['max_visits_per_candidate']
    assert choose(p,search,[0,0,1],safe,21)[1]=='DEFERRED'

@pytest.mark.parametrize('key,limit,reason',[('attempts','max_waypoints','WAYPOINT_BUDGET'),('no_gain','max_no_gain','NO_MEASURED_GAIN')])
def test_bounded_replanning(limits,key,limit,reason):
    r,p,s=setup_view(limits);setattr(r,key,limits[limit])
    assert choose(p,r,[0,0,1],s,10)[2]==reason
    assert choose(p,r,[0,0,1],s,10+limits['max_duration_s'])[2]=='TIME_BUDGET'

def test_cannot_complete_with_unknown_or_unproven_exclusions(limits):
    r,p,s=setup_view(limits);p['state']='SEARCH_COMPLETE'
    assert choose(p,r,[0,0,1],s,10)[1]=='DEFERRED'
    p['remaining']['UNKNOWN']=[];p['remaining']['UNOBSERVABLE']=[2]
    assert choose(p,r,[0,0,1],s,10)[1]=='DEFERRED'
    p['certified_excluded']=[2]
    p['candidates']=[]
    assert choose(p,r,[0,0,1],s,10)[1]=='SEARCH_COMPLETE'

def test_original_denominator_and_unique_partition(limits):
    _,p,_=setup_view(limits);p['total_room_cells']=3
    g=SimpleNamespace(free=np.array([False,True,True]),pilot=np.ones(3,dtype=bool))
    coverage_partition(p,g)
    p['remaining']['UNOBSERVABLE']=[2]
    with pytest.raises(ValueError):coverage_partition(p,g)


def test_cross_room_stops_before_any_future_leg(limits):
    from unittest.mock import Mock
    from mission_planner.room_executor import RoomController
    r=SimpleNamespace(limits=limits,run='r',launched='sha',session='s',region=0)
    e=SimpleNamespace(run='r',launched='sha',status_time=15.,pose_time=15.,pose={'xyz':[3,1,1]},
                      status={'room_session_id':'s','pose_fresh':True}, grid=SimpleNamespace(region_at=lambda xyz:1))
    c=SimpleNamespace(room=r,e=e,stop=Mock(),send=Mock())
    RoomController.active(c,15.)
    c.stop.assert_called_once_with('DEFERRED','OUT_OF_REGION',15.)
    c.send.assert_not_called()


def test_brief_exposure_stall_does_not_cancel_an_already_authorized_waypoint():
    from unittest.mock import Mock
    from mission_planner.room_executor import RoomController
    from mission_planner.waypoint_geometry import SOURCE

    grid = SimpleNamespace(region=3, sha='world', map_source='generated_sdf', frame_id='map',
                           region_at=lambda xyz: 3)
    packet = dict(source=SOURCE, pose_source='gazebo_ground_truth', map_source='generated_sdf',
                  frame_id='map', region_id=3, run_id='run', source_world_sha256='world',
                  input_launched_sha256='launch', exposure_monotonic=0., stamp_ns=1_000_000_000,
                  state='SEARCHING', checked=[1], selected={'xyz':[1, 0, 1], 'yaw_rad':0.})
    room = SimpleNamespace(
        limits={'status_max_age_s':.45, 'pose_max_age_s':.35, 'max_duration_s':100.,
                'exposure_max_age_s':2.8, 'input_wait_s':4.},
        run='run', launched='launch', session='session', region=3, token='a'*32,
        pending=None, start_time=0., state='SEARCHING', observe=Mock(), trace=Mock(),
    )
    status = dict(room_session_id='session', room_paused=False, auto_task_id='a'*32, auto_kind='ROOM',
                  motors_enabled=True, flight_state='FLYING', pose_fresh=True)
    executor = SimpleNamespace(
        status=status, status_time=10., run='run', launched='launch', pose_time=10.,
        pose={'xyz':[0, 0, 1.], 'stamp':10_000_000_000}, grid=grid,
        task={'room_session_id':'session'}, packet=packet, packet_received_at=0.,
        packet_received_count=5, phase='AUTO_NAVIGATING', tick_leg=Mock(),
    )
    controller = SimpleNamespace(room=room, e=executor, stop=Mock(), send=Mock())

    RoomController.active(controller, 10.)

    controller.stop.assert_not_called()
    executor.tick_leg.assert_called_once_with(10.)


def test_expired_pose_and_no_completion_without_ack(limits):
    from unittest.mock import Mock
    from mission_planner.room_executor import RoomController
    r=SimpleNamespace(limits=limits,run='r',launched='sha',session='s',token='t',pending=('SEARCH_COMPLETE','done',10.))
    e=SimpleNamespace(run='r',launched='sha',status_time=13.,pose_time=8.,pose={},status={'run_id':'r','room_session_id':'s','auto_task_id':'t','pose_fresh':False})
    c=SimpleNamespace(room=r,e=e,stop=Mock(),send=Mock(),finalized=Mock())
    RoomController.active(c,13.)
    c.stop.assert_called_once_with('FAILED','METRIC_POSE_TIMEOUT',13.)
    RoomController.acknowledge(c,13.)
    c.finalized.assert_called_once_with('FAILED','done; ZERO_RELEASE_ACK_TIMEOUT',13.,False)


@pytest.mark.parametrize('grant', [None, 'resumed'])
def test_room_stop_uses_current_grant_even_at_resume_deadline(grant):
    import json
    from unittest.mock import Mock
    from mission_planner.room_executor import RoomController
    r = SimpleNamespace(run='run', session='session', token='old', region=0)
    e = SimpleNamespace(status={'room_session_id':'session', 'auto_task_id':grant}, request=Mock())
    RoomController.send(SimpleNamespace(room=r, e=e), 'STOP', reason='TIME_BUDGET')
    sent = json.loads(e.request.publish.call_args.args[0].data)
    assert sent['task_id'] == grant and sent['room_session_id'] == 'session'
    assert sent['phase'] == 'STOP' and sent['body_velocity'] == [0.,0.,0.,0.]
