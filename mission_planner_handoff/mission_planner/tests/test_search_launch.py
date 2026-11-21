"""Search-launch contracts using the production readiness predicates with recorded-shaped data."""
import json
from pathlib import Path
import time
from types import SimpleNamespace

import pytest

from keybord_control import search_launch
from keybord_control.search_launch import ACTUATOR, CMD, INSPECTION, MAP, PLAN, REQUEST, SearchLaunch, TF_PARENTS
from keybord_control.ma52_scene import AUDITED_WORLD_SHA256


def ready_session(tmp_path, monkeypatch):
    monkeypatch.setattr(search_launch, 'PROJECT_ROOT', tmp_path)
    session = object.__new__(SearchLaunch)
    session.out = tmp_path
    session.scene = 'ma52'
    session.map_topic = MAP
    session.tf_parents = dict(TF_PARENTS)
    backend = tmp_path/'backend'
    backend.mkdir()
    launched = tmp_path/'backend/launched.sdf'
    launched.write_text('fixture world')
    launched_hash = search_launch.sha256_file(launched)
    archive = tmp_path/'current_others/logs/r_ma52_launched.sdf'
    archive.parent.mkdir(parents=True)
    archive.write_bytes(launched.read_bytes())
    for name, data in [('verified_world.json', {'run_id':'r','launched':str(launched),'launched_sha256':launched_hash}),
                       ('geometry_manifest.json',{'world_sha256':AUDITED_WORLD_SHA256})]:
        (backend/name).write_text(json.dumps(data))
    session.node = SimpleNamespace(ready=lambda:True,run_id='r')
    session.processes = {'simulation': SimpleNamespace(pid=123)}
    session.prior_tf_publishers = []
    session.tf_owners = {child:{parent} for child,parent in TF_PARENTS.items()}
    session.frame = dict(run_id='r', source='LIVE_RGB_SIM_POSE_DEBUG', map_source='sdf_debug',
                         pose_source='gazebo_ground_truth', frame_id='gazebo_world_debug',
                         source_world_sha256=AUDITED_WORLD_SHA256, eligible=267,
                         exposure_monotonic=time.monotonic(), input_launched_sha256=launched_hash)
    supervisor = 'manual_flight_supervisor_drone_0_123'
    graph={CMD:[supervisor],ACTUATOR:[supervisor],REQUEST:['ma52_single_view_executor'],
           PLAN:['mission_planner_inspection'],MAP:['simulation_3d_map'],INSPECTION:['target_mapping_pilot'],
           '/tf_static':['camera_compat_drone_0_123','simulation_3d_map','target_mapping_pilot']}
    session.owners=lambda t: graph.get(t,['ros_gz_bridge'])
    return session,graph


@pytest.mark.parametrize('wrong', [{'run_id':'older'}, {'source':'REPLAY'}, {'exposure_monotonic':0}])
def test_gui_readiness_requires_current_live_provenance(tmp_path,monkeypatch,wrong):
    s,_ = ready_session(tmp_path,monkeypatch)
    assert s.backend_ready()
    s.frame.update(wrong)
    assert not s.backend_ready()


@pytest.mark.parametrize('topic', [CMD, ACTUATOR, REQUEST, PLAN,'/tf_static','/drone_0/image'])
def test_duplicate_ownership_blocks_gui(tmp_path,monkeypatch,topic):
    s,g=ready_session(tmp_path,monkeypatch)
    additional = s.owners(topic)[0] if topic == '/tf_static' else 'unexpected'
    g[topic]=[*s.owners(topic),additional]
    with pytest.raises(RuntimeError):
        s.backend_ready()


def test_terminal_relay_keeps_partial_lines_and_reports_failed_detector(tmp_path,monkeypatch,capsys):
    s,_=ready_session(tmp_path,monkeypatch)
    s.log_offsets={}
    f = tmp_path/'backend/executor.log'
    f.write_text('[INFO] [AUTO_ROOM] Search complete\n[INFO] [AUTO_ROOM] Reg')
    s.relay()
    assert capsys.readouterr().out=='[AUTO_ROOM] Search complete\n'
    with f.open('a') as out:
        out.write('ion: 0\n')
    s.relay()
    assert capsys.readouterr().out=='[AUTO_ROOM] Region: 0\n'
    (tmp_path/'capture.log').write_text('[DETECTION] {"error": "inference worker exited"}\n')
    with pytest.raises(RuntimeError,match='inference worker exited'):
        s.relay()


@pytest.mark.parametrize('sequence,operator,seen,expected,actions',[
    (['FLYING','LANDING','STOPPED'],True,True,'CONFIRMED_STOPPED',['stop','land']),
    (['LANDING','STOPPED'],True,True,'CONFIRMED_STOPPED',[]),
    ([None],False,False,'PREARM_NO_OPERATOR',[]),
    ([None],False,True,'LANDING_UNCONFIRMED',[]),
    ([None],True,False,'LANDING_UNCONFIRMED',[]),
    (['STOPPED'],True,True,'CONFIRMED_STOPPED',['stop']),
])
def test_shutdown_waits_for_owned_supervisor_after_window_or_signal(tmp_path,monkeypatch,sequence,
                                                                  operator,seen,expected,actions):
    from keybord_control import run_manager
    tm=[123.]
    monkeypatch.setattr(run_manager.time,'monotonic',lambda:tm[0])
    sent=[]
    remaining=iter(sequence)
    sim=SimpleNamespace(pid=123,poll=lambda:None)
    node=SimpleNamespace(status=None, status_at=0.,action=sent.append,bind_simulation=lambda pid:None,
                         get_node_names=lambda: ['manual_flight_supervisor_drone_0_123'] if seen else [])
    def spin(node,timeout_sec):
        tm[0]+=.25
        state=next(remaining,None)
        if state is not None:
            node.status=dict(flight_state=state,motors_enabled=state!='STOPPED')
            node.status_at=tm[0]
    monkeypatch.setattr(run_manager.rclpy,'spin_once',spin)
    assert run_manager.shutdown_flight(node,sim,operator,lambda:None)==expected
    assert sent==actions


def test_own_new_rviz_display_reader_can_be_named_rviz(tmp_path,monkeypatch):
    s,_=ready_session(tmp_path,monkeypatch)
    s.existing_map_readers={b'old'}
    readers=[SimpleNamespace(node_name='rviz',endpoint_gid=b'old'),
             SimpleNamespace(node_name='other_listener',endpoint_gid=b'other')]
    s.node.get_subscriptions_info_by_topic=lambda topic:readers
    assert not s.rviz_subscribed()
    readers.append(SimpleNamespace(node_name='rviz',endpoint_gid=b'new'))
    assert s.rviz_subscribed()
