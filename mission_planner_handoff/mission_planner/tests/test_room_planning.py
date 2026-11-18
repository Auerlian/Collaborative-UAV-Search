import json
from types import SimpleNamespace

import numpy as np
import pytest

from mission_planner.observation_map import Observation
from mission_planner.region_map import RegionMap
from mission_planner.room_coverage import RoomCoverage
from mission_planner.viewpoint_planner import Planner
from mission_planner.waypoint_geometry import Clearance


@pytest.fixture(scope='module')
def world():
    return RegionMap()


def accepted_frame(m, stamp=1_000_000_000):
    return dict(position=[-7.65,-5.9,1.05],quaternion=[0.,0.,0.,1.],K=m.k.tolist(),stamp=stamp,
                status='COMPLETE',match={'method':'exact_timestamp','matched_stamp_ns':stamp},
                optical_frame='drone_0/camera_optical_frame',age_s=.05,count=2,confirmed_ids=[],
                observed_track_ids=[1,2])


def test_room_model_and_reachability_partition(world):
    other=world.for_region(1)
    assert world.region==0 and other.region==1
    assert world.xyz is other.xyz and not (world.free & other.free).any()
    p=Planner(other)
    c=Clearance(other)
    pos=next(pos for pos in p.positions if c.reachable(pos,[pos])[0])
    decision,rows=p.decide(pos,1,clearance=c)
    ids=[i for group in decision['remaining'].values() for i in group]
    assert len(ids)==len(set(ids))==other.free.sum()
    assert set(ids)==set(np.flatnonzero(other.free))
    assert decision['total_room_cells']==int(other.pilot.sum())
    assert all(other.region_at(r['xyz'])==1 and c.reachable(pos,[r['xyz']])[0] for r in rows)
    safe_ids={r['id'] for r in rows}
    rejected={i for group in decision['rejected_views'].values() for i in group}
    assert not safe_ids & rejected and safe_ids | rejected==set(range(len(p.views)))


def test_finite_candidate_blind_area_defers(world):
    # All legal positions but only one artificial yaw sample and a tiny finite view mask.
    p=Planner(world)
    c=Clearance(world)
    pos=next(pos for pos in p.positions if c.reachable(pos,[pos])[0])
    p.masks[:]=False
    p.obs.checked[np.flatnonzero(world.free)[:-1]]=True
    decision,_=p.decide(pos,1,clearance=c)
    assert decision['state']=='DEFERRED'
    assert len(decision['remaining']['UNOBSERVABLE'])==1
    assert not decision['certified_excluded']
    assert .95 < decision['coverage'] < 1.


def test_continuous_range_proof_without_changing_denominator():
    # A cell outside the range of every possible admissible optical center.
    p=Planner.__new__(Planner)
    cells=np.array([[.5,.5,.5], [12.,12.,.5]])
    p.m=SimpleNamespace(xyz=cells, free=np.ones(2,dtype=bool),step=.5,
                        cfg={'effective_range_m':1.})
    c=SimpleNamespace(room=np.array([[0.,0.],[1.,1.]]),margin=np.array([.1,.1,.1]),
                      ceiling=1.,boxes=[])
    assert p._certify_range_exclusions(c).tolist()==[False,True]


def test_checkpoint_revisit_and_wrong_reference(world,tmp_path):
    stream='a'*32
    first=RoomCoverage(tmp_path,world,'run_pilot','live_sha',stream,0)
    f=accepted_frame(world)
    obs=Observation(world)
    assert obs.update(f)>0
    fields=first.record(obs,f)
    assert fields['detection_records']==2 and fields['confirmed_track_ids']==[]
    assert len(fields['frame_observed_track_ids'])==2
    assert fields['accepted_exposures']==1
    for other in [world.for_region(1),world]:
        ledger=RoomCoverage(tmp_path,other,'run_pilot','live_sha',stream,0)
        restored=Observation(other)
        ledger.restore(restored)
        if other.region==1:
            assert not restored.checked.any()
        else:
            assert np.array_equal(restored.checked,obs.checked)
            with pytest.raises(ValueError):restored.update(f)
            assert ledger.detections==2
            same=accepted_frame(world,2_000_000_000)
            assert restored.update(same)==0
            assert ledger.record(restored,same)['detection_records']==4
    with pytest.raises(ValueError,match='contract'):
        RoomCoverage(tmp_path,world,'run_pilot','different_sha',stream,0).restore(Observation(world))
    for run,stream_id,epoch in [('run_other',stream,0),('run_pilot','b'*32,0),('run_pilot',stream,1)]:
        ledger=RoomCoverage(tmp_path,world,run,'live_sha',stream_id,epoch)
        fresh=Observation(world);ledger.restore(fresh)
        assert not fresh.checked.any() and ledger.detections==0

    bad=json.loads(first.path.read_text())
    bad['data']['checked']=[]
    first.path.write_text(json.dumps(bad))
    with pytest.raises(ValueError,match='hash'):
        first.restore(Observation(world))


def test_frame_dispatch_manual_room_entry_and_return(world,tmp_path,monkeypatch):
    from unittest.mock import Mock
    from std_msgs.msg import String
    import time
    from mission_planner import planner_node
    from mission_planner.viewpoint_planner import DecisionLog

    monkeypatch.setattr(planner_node,'ROOT',tmp_path)
    p=Planner(world)
    c=Clearance(world)
    n=SimpleNamespace(p=p,clearance=c,room_models={0:(p,c)},coverage=None,stream=None,epoch=None,
                      run='run_fixture',launched='sha',retired_streams=set(),last_stamp=None,
                      last=0.,active=False,last_decision=None,out=tmp_path/'test_live',max_travel=None,
                      policy='search_priority',layers=Mock(),get_logger=Mock(),view_pub=Mock())
    n.log=DecisionLog(n.out)
    n.pause=Mock()
    n.resume_room=lambda *args:planner_node.Inspection.resume_room(n,*args)

    def emit(frame):
        n.last=0.
        f={**frame,'epoch':0,'pose_stream_id':'a'*32,'run_id':n.run,
           'received_monotonic':time.monotonic()-.01}
        planner_node.Inspection.frame(n,String(data=json.dumps(f)))

    def packet():
        return json.loads(n.view_pub.publish.call_args.args[0].data)

    try:
        f=accepted_frame(world);emit(f);first=packet()
        assert first['region_id']==0 and first['source']=='LIVE_RGB_SIM_POSE_DEBUG'
        assert first['detection_records']==2
        other=world.for_region(1)
        pos=other.xyz[other.free][0].tolist()
        outside=dict(f,position=pos,stamp=2_000_000_000,match={'method':'exact_timestamp','matched_stamp_ns':2_000_000_000})
        emit({**outside,'status':'WAITING'})
        assert n.p.m.region==0 and n.view_pub.publish.call_count==1
        emit(outside);second=packet()
        assert second['region_id']==1 and second['detection_records']==2
        assert not set(first['checked'])&set(second['checked'])
        emit(accepted_frame(world,1_500_000_000))
        assert n.p.m.region==1 and n.view_pub.publish.call_count==2
        emit(accepted_frame(world,3_000_000_000));back=packet()
        assert back['region_id']==0 and back['first_restored_stamp_ns']==f['stamp']
        assert back['checked']==first['checked'] and back['detection_records']==4
        assert back['frame_new_cells']==0
        assert n.layers.set_map.call_count==3
        assert len(n.log.candidates.name)>0 and back['candidate_sequence']==3
        assert n.view_pub.publish.call_count==3
        emit(accepted_frame(world,3_000_000_000))
        assert n.view_pub.publish.call_count==3
    finally:
        n.log.close()
