"""Verify that geometric completion retires the active leg and waits for the owner's receipt."""
import json
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_msgs.msg import String

from keybord_control.supervisor import FlightSupervisor
from mission_planner.room_executor import RoomController
from mission_planner.room_search import CATEGORIES, completion_reason
from mission_planner.tests.test_room_authority import action, request, supervisor


def packet():
    return dict(state='SEARCH_COMPLETE', checked=[0], selected=None, candidates=[],
                remaining={k:[] for k in CATEGORIES}, certified_excluded=[], eligible=1)


def controller():
    reason = 'ALL_ELIGIBLE_CELLS_OBSERVED'
    r = SimpleNamespace(run='r', launched='w', session='s', token='a'*32, region=0,
                        closed=False, pending=None, start_time=0., zero_confirmed=False,
                        limits=dict(status_max_age_s=.45, pose_max_age_s=.35, max_duration_s=100.,
                                    exposure_max_age_s=3., stop_ack_s=2.),
                        observe=Mock(), trace=Mock(), decision=Mock())
    s = dict(run_id='r', auto_kind='ROOM', room_session_id='s', auto_task_id=r.token, pose_fresh=True,
             motors_enabled=True, flight_state='FLYING', control_mode='AUTO_ALIGNING')
    e = SimpleNamespace(run='r', launched='w', status=s, status_time=10., pose_time=10.,
                        task={'room_session_id':'s'}, pose={'xyz':[0,0,1], 'stamp':10}, phase='AUTO_ALIGNING',
                        packet=packet(), grid=SimpleNamespace(region_at=lambda xyz:0),
                        tick_leg=Mock(), request=Mock())
    c = object.__new__(RoomController)
    c.e, c.room, c.finalized, c.publish = e, r, Mock(), Mock()
    def finish(_, why, *, release):
        assert not release and why == reason
        e.task, e.phase, e.goal = None, 'IDLE', None
    e.finish=Mock(side_effect=finish)
    return c,reason


def test_transit_coverage_preempts_alignment_and_clears_goal(monkeypatch):
    c,why = controller()
    e,r = c.e,c.room
    monkeypatch.setattr('mission_planner.room_executor.validate_view', lambda *args:None)
    c.active(10.)
    e.tick_leg.assert_not_called()
    e.finish.assert_called_once_with(False,why,release=False)
    assert e.phase == 'IDLE' and e.task is None and e.goal is None
    msg=json.loads(e.request.publish.call_args.args[0].data)
    assert msg['phase']=='STOP' and msg['body_velocity']==[0,0,0,0]
    r.trace.assert_called_once_with('STOPPING',why,10.)
    assert r.pending==('SEARCH_COMPLETE',why,10.)
    r.decision.assert_called_once_with(e.packet,None,why)


def released(why):
    return dict(run_id='r', room_session_id=None, auto_task_id=None, auto_kind=None, room_paused=False,
                motors_enabled=True, keyboard_active=True, control_mode='KEYBOARD', flight_state='FLYING',
                manual_input_ready=True, status_utc='timestamp', last_room_release={'reason':why,'room_session_id':'s'},
                command_body_frame=dict.fromkeys(('forward_x_mps','left_y_mps','up_z_mps','yaw_z_radps'),0.))


@pytest.mark.parametrize('fault', ['yaw_z_radps','forward_x_mps','left_y_mps','up_z_mps',
                                   'manual_not_ready','stale','unreleased','other_owner','wrong_receipt','motors_off','aligning'])
def test_timeout_cannot_report_success_or_emit_a_new_leg(fault):
    c,why=controller()
    e,r=c.e,c.room
    r.pending=('SEARCH_COMPLETE',why,10.)
    s=released(why)
    e.status, e.task, e.status_time=s,None,11.99
    if fault in s['command_body_frame']:
        s['command_body_frame'][fault]=.03
    elif fault=='manual_not_ready': s['manual_input_ready']=False
    elif fault=='stale': e.status_time=9.
    elif fault=='unreleased': s.update(room_session_id='s',auto_task_id=r.token)
    elif fault=='other_owner': s.update(room_session_id='new',auto_task_id='other')
    elif fault=='wrong_receipt': s['last_room_release']['room_session_id']='other'
    elif fault=='motors_off': s['motors_enabled']=False
    elif fault=='aligning': s['control_mode']='AUTO_ALIGNING'
    c.acknowledge(12.)
    c.finalized.assert_called_once_with('FAILED',why+'; ZERO_RELEASE_ACK_TIMEOUT',12.,False)
    e.tick_leg.assert_not_called()


def test_documented_ack_requires_matching_grant_and_allows_manual_landing(supervisor):
    s=supervisor
    action(s,'room_toggle')
    session=s.room_session_id
    request(s,'AUTO_ALIGNING',body_velocity=[0,0,0,.2])
    reason='ALL_ELIGIBLE_CELLS_OBSERVED'
    request(s,'STOP',reason=reason,body_velocity=[0]*4)
    assert s.last_room_release['room_session_id']==session and s.last_room_release['reason']==reason
    assert not s.current_command.any() and not s.auto_command.any() and s.motors_enabled
    s.input_blocked_until=0.
    assert s._control_mode(True,False)=='KEYBOARD'
    s._on_input(String(data=json.dumps({'source_id':'window','sequence':1,'focus':True,'forward':1})))
    assert s.input_data['forward']==1
    action(s,'land')
    assert s.flight_state=='LANDING' and s.motors_enabled


def test_ack_records_exact_supervisor_output_before_finalization():
    c,why=controller()
    c.room.pending=('SEARCH_COMPLETE',why,10.)
    c.e.task=None
    c.e.status=released(why)
    c.e.status_time=10.1
    c.acknowledge(10.15)
    c.finalized.assert_called_once_with('SEARCH_COMPLETE',why,10.15,True)
    assert c.room.stop_receipt['manual_control_ready']
    assert list(c.room.stop_receipt['command_body_frame'].values()) == [0,0,0,0]


def test_complete_h_cannot_renew_grant_and_stale_packet_cannot_bypass_gate(supervisor):
    s=supervisor
    s.world_info['launched_file_sha256']='launched'
    p=dict(run_id=s.run_id,source='LIVE_RGB_SIM_POSE_DEBUG',frame_id='gazebo_world_debug',
           map_source='sdf_debug',pose_source='gazebo_ground_truth',source_world_sha256=s.world_info['source_sha256'],
           input_launched_sha256='launched',valid_until_monotonic=time.monotonic()+2,
           state='SEARCH_COMPLETE',selected=None)
    for update in ({},{'state':'SEARCHING','selected':{'id':2},'valid_until_monotonic':0}):
        s._on_room_offer(String(data=json.dumps({**p,**update})))
        action(s,'room_toggle')
        assert not s.auto_task and not s.room_session_id and not s.auto_command.any()
    s._on_room_offer(String(data=json.dumps({**p,'state':'SEARCHING','selected':{'id':2}})))
    action(s,'room_toggle')
    assert s.auto_kind=='ROOM' and s.room_session_id


def test_no_completion_with_positive_gain_or_contradictory_selected_goal():
    p=packet()
    assert completion_reason(p)
    assert not completion_reason({**p,'candidates':[{'expected_new_cells':1}]})
    assert not completion_reason({**p,'selected':{'id':1}})
    assert not completion_reason({**p,'state':'DEFERRED'})


def test_closed_timeout_keeps_releasing_only_its_own_grant():
    c,_=controller()
    c.room.closed=True
    c.room.reason='ZERO_RELEASE_ACK_TIMEOUT'
    assert c.tick(12.)
    msg=json.loads(c.e.request.publish.call_args.args[0].data)
    assert msg['phase']=='STOP' and not any(msg['body_velocity'])
    c.e.status.update(room_session_id=None,auto_kind=None)
    assert c.tick(12.05) is False
    assert c.e.request.publish.call_count==1
