"""Opt-in MA52 simulator test. Only native camera-window keys authorize motion."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time

from PIL import ImageGrab
# The existing waypoint probe loads the project's ROS domain at import time.
requested_domain = os.environ.get('ROS_DOMAIN_ID')

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import yaml
from keybord_control.common import write_json_atomic
from keybord_control.supervisor import STATUS_QOS
from mission_planner.tests.waypoint_live_probe import PilotInput, Observer, screenshot, ROOT
from mission_planner.region_map import RegionMap
from mission_planner.waypoint_geometry import Clearance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--check-terminal', action='store_true',
                        help='check both final Twist topics, continued hover and repeated H after completion')
    args = parser.parse_args()
    output = args.out.resolve()
    output.mkdir(exist_ok=True, parents=True)
    result_file = output / 'auto_room_probe.json'
    if result_file.exists():
        raise FileExistsError(result_file)
    budget = yaml.safe_load((ROOT/'mission_planner/config.yaml').read_text())['auto_room']['max_duration_s']
    rclpy.init(domain_id=int(requested_domain) if requested_domain is not None else None)
    n = Observer()
    r = {'status': 'RUNNING', 'run_id': None, 'room_states': [], 'source': 'native X11 keys on simulator'}
    x = None
    owned_takeoff = False
    rooms = {}
    view = {}
    received = {}
    statuses = {}
    timeline = None
    rows = []
    if args.check_terminal:
        timeline = (output/'control_timeline.jsonl').open('x', buffering=1)

    def record(topic, **values):
        if timeline is not None:
            row = dict(t=time.monotonic(), topic=topic, **values)
            timeline.write(json.dumps(row)+'\n')
            rows.append(row)
    f = (output/'observed_live_coverage.csv').open('x')
    data = csv.writer(f)
    data.writerow(('wall_monotonic','run_id','epoch','exposure_stamp_ns','room','checked','eligible','new','planner_state'))

    def received_view(msg):
        packet = json.loads(msg.data)
        if packet.get('run_id') != (n.status or {}).get('run_id'):
            return
        view.clear()
        if packet.get('source') != 'LIVE_RGB_SIM_POSE_DEBUG':
            return
        if not (packet.get('map_source')=='sdf_debug' and packet.get('pose_source')=='gazebo_ground_truth'
                and packet.get('frame_id')=='gazebo_world_debug'):
            return
        view.update({k:packet[k] for k in ('run_id','region_id','epoch','source_world_sha256',
                                           'input_launched_sha256','stamp_ns','eligible','exposure_monotonic')})
        view.update(checked_count=len(packet['checked']), state=packet['state'])
        record('view', stamp=packet['stamp_ns'], checked=view['checked_count'], eligible=packet['eligible'],
               state=packet['state'], selected=(packet.get('selected') or {}).get('id'))
        data.writerow((time.monotonic(),view['run_id'],view['epoch'],view['stamp_ns'],view['region_id'],
                       view['checked_count'],view['eligible'],packet['frame_new_cells'],view['state']))
        f.flush()

    def received_room(msg):
        s=json.loads(msg.data)
        if s.get('run_id') != r['run_id'] or not s.get('room_session_id'):
            return
        sid=s['room_session_id']
        frames = {('gazebo_world_debug','sdf_debug'), ('map','generated_sdf')}  # MA52, generated worlds
        if (s.get('frame_id'),s.get('map_source')) not in frames or s.get('pose_source')!='gazebo_ground_truth':
            return
        old=rooms.get(sid,{})
        if (old.get('state'),old.get('reason'),old.get('waypoints_completed')) != (s['state'],s.get('reason'),s.get('waypoints_completed')):
            r['room_states'].append({k:s.get(k) for k in ('room_session_id','region_id','state','reason','zero_confirmed',
                                             'waypoints_completed','waypoints_attempted','checked_count','eligible','exposure_stamp_ns')})
            print('room',sid[:8],s['state'],s.get('reason'),s.get('waypoints_completed'),flush=True)
            write_json_atomic(result_file,r)
        rooms[sid]=s
        received[sid]=time.monotonic()
        record('room', session=sid, state=s['state'], zero=s.get('zero_confirmed'), reason=s.get('reason'))

    def received_status(msg):
        statuses.update(json.loads(msg.data))
        statuses['received']=time.monotonic()
        record('supervisor', utc=statuses.get('status_utc'), mode=statuses.get('control_mode'),
               grant=statuses.get('auto_task_id'), session=statuses.get('room_session_id'),
               command=statuses.get('command_body_frame'), motors=statuses.get('motors_enabled'),
               flight=statuses.get('flight_state'), reason=statuses.get('auto_reason'))

    n.create_subscription(String,'/mission_planner/live_viewpoint',received_view,2)
    n.create_subscription(String,'/mission_planner/auto_room/status',received_room,STATUS_QOS)
    n.create_subscription(String,'/manual_control/drone_0/status',received_status,STATUS_QOS)
    if args.check_terminal:
        def twist(topic, msg):
            record(topic, command=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z])
        for topic in ('/drone_0/cmd_vel','/manual_control/drone_0/actuator/cmd_vel'):
            n.create_subscription(Twist,topic,lambda m, t=topic:twist(t,m),10)
        def auto_request(msg):
            payload=json.loads(msg.data)
            record('request', phase=payload.get('phase'), command=payload.get('body_velocity'),
                   session=payload.get('room_session_id'), sent=payload.get('sent'))
        n.create_subscription(String,'/manual_control/drone_0/auto_request',auto_request,10)

    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.015)

    def until(fn, seconds, label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if fn():return
            pump(.04)
        raise RuntimeError('timeout: '+label+'; last supervisor '+str({k:statuses.get(k) for k in
                ('control_mode','flight_state','auto_task_id','room_session_id','room_paused','room_reason','auto_reason')}))

    def zero():
        return (time.monotonic()-statuses.get('received',0)<.45 and statuses.get('command_body_frame')
                and all(abs(c)<1e-8 for c in statuses['command_body_frame'].values()))

    def fresh_view():
        return (view and view.get('run_id')==r['run_id'] and
                0<=time.monotonic()-view['exposure_monotonic']<2.)

    def begin():
        until(fresh_view,12,'fresh exposure')
        x.tap('h')
        until(lambda:statuses.get('room_session_id') and statuses.get('auto_kind')=='ROOM' and
              statuses.get('auto_task_id') and not statuses.get('room_paused'),3,'H grant')
        return statuses['room_session_id'],statuses['auto_task_id']

    try:
        until(lambda:statuses.get('origin_ready') and statuses['keyboard_active'] and n.position and
              view and view['run_id']==statuses.get('run_id'),100,'grounded live room')
        r['run_id']=statuses['run_id']
        if statuses['flight_state']!='STOPPED' or statuses['motors_enabled']:
            raise RuntimeError('fresh grounded aircraft required')
        topics=('/drone_0/cmd_vel','/manual_control/drone_0/actuator/cmd_vel','/manual_control/drone_0/auto_request')
        def owners():
            return {topic:[p.node_name for p in n.get_publishers_info_by_topic(topic)] for topic in topics}
        until(lambda:all(len(v)==1 and v[0]!='_NODE_NAME_UNKNOWN_' for v in owners().values()),10,'single command owners')
        r['publisher_owners']=owners()
        assert r['publisher_owners'][topics[0]]==r['publisher_owners'][topics[1]]
        if args.check_terminal:
            r['nodes_at_takeoff']=sorted(n.get_node_names())
            r['publishers_at_takeoff']={t:[ep.node_name for ep in n.get_publishers_info_by_topic(t)]
                for t in ('/clock','/drone_0/image','/drone_0/camera_info','/tf_static',
                          '/mission_planner/live_viewpoint','/mission_planner/auto_room/status')}
        until(lambda:'Collaborative UAV Search' in subprocess.check_output(['xwininfo','-root','-tree'],text=True),
              25,'camera window')
        x=PilotInput()
        x.focus();pump(.7)
        x.tap('h');pump(.45)
        assert not statuses['auto_task_id'] and not statuses['room_session_id']
        r['ground_rejection']=statuses['auto_reason']
        x.tap('t');owned_takeoff=True
        until(lambda:statuses['flight_state']=='FLYING',20,'takeoff')
        pump(1.25)
        r['takeoff_xyz']=n.position
        # Grant, pause during the first leg, resume the same session, then cancel.
        # No completed waypoint or synthetic exposure is added by this check.
        sid,token=begin()
        r['precheck_session']=sid
        until(lambda:rooms.get(sid,{}).get('state')=='SEARCHING',10,'initial active room')
        x.tap('h');until(lambda:statuses.get('room_paused') and statuses.get('room_session_id')==sid and
                         not statuses['auto_task_id'] and zero(),3,'H pause and zero')
        until(lambda:rooms.get(sid,{}).get('state')=='PAUSED',5,'planner pause feedback')
        r['paused_motors_enabled']=statuses['motors_enabled']
        new_sid,new_token=begin()
        assert new_sid==sid and new_token!=token
        until(lambda:rooms.get(sid,{}).get('state') in ('REPLANNING','SEARCHING'),5,'same room resumed')
        x.tap('x')
        until(lambda:not statuses['auto_task_id'] and not statuses['room_session_id'] and zero(),4,'X released room')
        until(lambda:rooms.get(sid,{}).get('state') in ('CANCELLED','CANCELED','DEFERRED','FAILED'),
              6,'X terminal feedback')
        assert rooms[sid]['waypoints_completed']==0
        r['precheck_final']=rooms[sid]
        pump(.65)
        r['before_H']=dict(view)
        sid,token=begin()
        assert sid!=new_sid
        r['main_session']=sid
        write_json_atomic(result_file,r)
        terminal={'SEARCH_COMPLETE','DEFERRED','FAILED','CANCELLED','CANCELED'}
        until(lambda:rooms.get(sid,{}).get('state') in terminal,budget+20,'room terminal state')
        until(lambda:not statuses.get('auto_task_id') and not statuses.get('room_session_id') and zero(),5,'terminal zero command')
        r['room_result']=rooms[sid]
        r['zero_after_terminal']=bool(zero())
        r['terminal_flight_state']=statuses['flight_state']
        r['terminal_motors_enabled']=statuses['motors_enabled']
        assert statuses['flight_state']=='FLYING' and statuses['motors_enabled']
        # Exclude expired/stale DDS results; compare the independent LIVE subscription.
        until(lambda:fresh_view() and view['stamp_ns'] >= (rooms[sid].get('exposure_stamp_ns') or 0),5,'terminal live exposure')
        r['after_H']=dict(view)
        assert r['after_H']['region_id']==r['before_H']['region_id']==rooms[sid]['region_id']
        assert r['before_H']['epoch']==r['after_H']['epoch']
        assert r['after_H']['checked_count']>=r['before_H']['checked_count']
        if args.check_terminal:
            if rooms[sid]['state']!='SEARCH_COMPLETE':
                raise RuntimeError('the room did not reach geometric completion')
            stopped=next(q['t'] for q in rows if q['topic']=='room' and q['state']=='SEARCH_COMPLETE' and q['session']==sid)
            pump(5.)
            x.tap('h')
            pump(5.)
            end=time.monotonic()
            readings=[q for q in rows if stopped<=q['t']<=end]
            measured={}
            for topic in topics[:2]:
                samples=[q for q in readings if q['topic']==topic]
                if len(samples)<25:
                    raise RuntimeError('insufficient measurements on '+topic)
                measured[topic]={'messages':len(samples),'max_abs_component':max(abs(v) for q in samples for v in q['command'])}
            supervisor=[q for q in readings if q['topic']=='supervisor']
            views_seen=[q for q in readings if q['topic']=='view']
            requests=[q for q in readings if q['topic']=='request']
            r['post_completion']={'start_monotonic':stopped,'end_monotonic':end,'duration_s':end-stopped,
                'velocity_topics':measured,'supervisor_messages':len(supervisor),'views':len(views_seen),
                'modes':sorted({q['mode'] for q in supervisor}),'auto_requests':len(requests),
                'new_recommendations':sum(q['selected'] is not None for q in views_seen),
                'grants_after_completion':sum(q['grant'] is not None or q['session'] is not None for q in supervisor),
                'repeat_H_reason':statuses.get('auto_reason')}
            write_json_atomic(result_file,r)
            assert all(v['max_abs_component']==0 for v in measured.values())
            assert len(supervisor)>=10 and len(views_seen)>=3 and not requests
            assert len(rooms)==2 and all(not q['grant'] and not q['session'] and q['motors'] and
                q['flight']=='FLYING' and not q['mode'].startswith('AUTO') for q in supervisor)
            assert not any(q['selected'] is not None for q in views_seen)
            geometry = subprocess.check_output(['xwininfo','-id',hex(x.window)],text=True,timeout=5)
            left, top, width, height = [int(re.search(key+r':\s*(-?\d+)',geometry).group(1))
                for key in ('Absolute upper-left X','Absolute upper-left Y','Width','Height')]
            ImageGrab.grab(bbox=(left,top,left+width,top+height)).save(output/'camera_room_terminal.png')
        screenshot(x,output/'rviz_room_terminal.png')
        pump(.55)
        grid=RegionMap()
        clearance=Clearance(grid)
        p=list(n.position);yaw=n.yaw
        for key,sign in [('w',1),('s',-1)]:
            if grid.region_at(p)!=grid.region or not clearance.reachable(p,[[p[0]+sign*.1*math.cos(yaw),
                    p[1]+sign*.1*math.sin(yaw),p[2]]])[0]:
                continue
            x.key(key,True)
            try:
                until(lambda:sign*statuses['command_body_frame']['forward_x_mps']>.015,1.5,'manual takeover '+key)
                r['manual_command']={'key':key,'forward_mps':statuses['command_body_frame']['forward_x_mps']}
            finally:
                x.key(key,False)
            break
        pump(.45)
        x.tap('l')
        until(lambda:statuses['flight_state']=='STOPPED' and not statuses['motors_enabled'],36,'controlled landing')
        owned_takeoff=False
        r['landing_xyz']=n.position
        if rooms[sid]['state'] in ('SEARCH_COMPLETE','DEFERRED') and rooms[sid].get('zero_confirmed') and rooms[sid]['waypoints_completed']>=2 and r.get('manual_command'):
            r['status']='PASS'
        else:
            r['status']='PARTIAL'
        print('room probe',r['status'],sid,rooms[sid]['state'],rooms[sid]['reason'],flush=True)
    except BaseException as e:
        r.update(status='FAIL',error=str(e))
        raise
    finally:
        try:
            if x and owned_takeoff and statuses.get('flight_state')!='STOPPED':
                x.release_physical_inputs()
                x.focus();pump(.45);x.tap('l')
                until(lambda:statuses.get('flight_state')=='STOPPED' and not statuses['motors_enabled'],40,'cleanup landing')
                r['cleanup_landed']=True
        finally:
            if x:x.close()
            write_json_atomic(result_file,r)
            f.close()
            if timeline is not None:
                timeline.close()
            n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':
    main()
