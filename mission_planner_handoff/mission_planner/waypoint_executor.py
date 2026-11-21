"""Execute one operator-authorized environmental viewpoint in the verified MA52 simulation."""
import csv
import json
import math
from pathlib import Path
import re
import time

import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from keybord_control.common import write_json_atomic
from keybord_control.supervisor import STATUS_QOS
from .inputs import verify_run
from .room_executor import RoomController
from .room_search import room_limits
from .region_map import FRAME, ROOT, RegionMap
from .waypoint_geometry import Clearance, errors, track, validate_view

OUTPUT = ROOT / 'mission_planner/outputs/auto_runs'
PREFIX = '/manual_control/drone_0/'
TIMEOUT = 120.
ZERO = [0.]*4


def coverage_png(path, grid, packet):
    checked=set(packet['checked'])
    occluded=set(packet['occluded'])
    cells=np.flatnonzero(grid.pilot)
    low=grid.indices[cells,:2].min(0)
    high=grid.indices[cells,:2].max(0)
    width,height=(high-low+1)*15
    image=Image.new('RGB',(int((width+15)*3+10),int(height+62)),(28,32,38))
    draw=ImageDraw.Draw(image)
    draw.text((6,3),f"Room {grid.region} | LIVE | {len(checked)} / {packet['eligible']} | stamp {packet['stamp_ns']}",fill='white')
    for layer,name in enumerate(('Low','Middle','High')):
        draw.text((7+layer*(width+15),23),name,fill='white')
    for i in cells:
        x,y,k=grid.indices[i]
        left=int(7+k*(width+15)+(x-low[0])*15)
        top=int(43+(high[1]-y)*15)
        rgb=(74,82,92) if grid.occupied[i] else (36,207,110) if i in checked else (255,209,33) if i in occluded else (43,125,240)
        draw.rectangle((left,top,left+13,top+13),fill=rgb)
    image.save(path)


def trajectory_metrics(rows):
    """Measure path length and moving time from successive Gazebo odometry samples."""
    distance = 0.
    moving = 0.
    span = 0.
    for start, end in zip(rows, rows[1:]):
        seconds = (end[0] - start[0]) / 1e9
        if seconds <= 0:
            raise ValueError('non-increasing trajectory time')
        distance += math.dist(start[1:4], end[1:4])
        span += seconds
        if .5*(start[5]+end[5]) >= .02 or .5*(start[6]+end[6]) >= .03:
            moving += seconds
    return dict(path_length_m=distance, measured_motion_sim_s=moving, trajectory_span_sim_s=span)


class Executor(Node):
    def __init__(self):
        super().__init__('ma52_single_view_executor')
        self.grid=RegionMap()
        self.clearance=Clearance(self.grid)
        self.run=self.launched=self.pose=self.packet=self.task=self.last_id=None
        self.packet_received_at=None;self.packet_received_count=0
        self.status={}
        self.status_time=self.pose_time=0.
        self.request=self.create_publisher(String,PREFIX+'auto_request',5)
        self.create_subscription(String,PREFIX+'run_info',self.info,STATUS_QOS)
        self.create_subscription(String,PREFIX+'status',self.on_status,STATUS_QOS)
        self.create_subscription(String,'/mission_planner/live_viewpoint',self.on_view,5)
        self.create_subscription(Odometry,'/evaluation/drone_0/ground_truth',self.on_pose,qos_profile_sensor_data)
        self.limits = room_limits(self.grid.cfg)
        self.rooms = RoomController(self, ROOT/"mission_planner/outputs/auto_room_runs")
        self.create_timer(.05,self.tick)

    def info(self,msg):
        try:
            data=json.loads(msg.data)
            if (data['run_id'],data['world']['launched_file_sha256'])==(self.run,self.launched):
                return
            digest=verify_run(self.grid,data,live=True)
            if self.task:self.finish(False,'simulation instance changed')
            self.run,self.launched=data['run_id'],digest
        except (OSError,ValueError,KeyError,TypeError) as exc:
            self.run=self.launched=None
            self.get_logger().warning(str(exc),throttle_duration_sec=5.)

    def on_status(self,msg):
        self.status=json.loads(msg.data)
        self.status_time=time.monotonic()

    def on_view(self,msg):
        self.packet=json.loads(msg.data)
        self.packet_received_at=time.monotonic();self.packet_received_count+=1

    def on_pose(self,msg):
        if (msg.header.frame_id,msg.child_frame_id)!=('map','drone_0'):
            self.pose=None
            return
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if self.pose and stamp<self.pose['stamp']:
            if self.rooms.room and not self.rooms.room.closed:
                self.rooms.stop('FAILED', 'ODOMETRY_CLOCK_REWIND', time.monotonic())
            elif self.task:
                self.finish(False,'odometry clock rewind')
            self.packet=None
        if self.pose and stamp==self.pose['stamp']:return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        t=msg.twist.twist
        values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w,t.linear.x,t.linear.y,t.linear.z,t.angular.z]
        if not np.isfinite(values).all() or not .99<np.linalg.norm(values[3:7])<1.01:
            self.pose=None
            return
        attitude = Rotation.from_quat(values[3:7])
        self.pose=dict(stamp=stamp,xyz=values[:3],attitude=attitude,yaw=float(attitude.as_euler('xyz')[2]),
                       speed=float(np.linalg.norm(values[7:10])),turn=abs(t.angular.z))
        self.pose_time=time.monotonic()

    def select_region(self, region):
        if region != self.grid.region:
            grid = self.grid.for_region(region)
            clearance = Clearance(grid)
            self.grid, self.clearance = grid, clearance

    def send(self,phase,velocity=ZERO,reason=''):
        if self.task.get('room_session_id'):
            self.rooms.send(phase,velocity,reason)
            return
        self.request.publish(String(data=json.dumps(dict(run_id=self.task['run_id'],task_id=self.task['task_id'],
            sent=time.monotonic(),phase=phase,body_velocity=velocity,reason=reason))))

    def fresh(self,now,selection):
        if now-self.status_time>.45 or self.status.get('run_id')!=self.run or not self.run:
            raise ValueError('missing or stale verified flight session')
        if self.status['flight_state']!='FLYING' or not self.status['pose_fresh']:
            raise ValueError('airborne pose interlock')
        if not self.pose or now-self.pose_time>.35:
            raise ValueError('missing or stale metric odometry')
        validate_view(self.packet or {},self.grid,self.run,self.launched,now,self.pose['stamp'],selection)

    def start(self,token,now,room_goal=None):
        self.last_id=token
        self.task=dict(run_id=self.run,task_id=token,region_id=self.grid.region,
                       frame_id=getattr(self.grid, 'frame_id', FRAME),
                       map_source=getattr(self.grid, 'map_source', 'sdf_debug'),
                       pose_source='gazebo_ground_truth',
                       mode=getattr(self.grid, 'map_source', 'sdf_debug').upper(),started=now)
        self.before=self.latest=self.settled_stamp=self.arrival_capture=None
        self.stable_since=None
        self.trajectory=[]
        self.goal=None
        self.phase='AUTO_NAVIGATING'
        if room_goal is None:
            self.send(self.phase)
            if self.pose is not None:
                region = self.grid.region_at(self.pose['xyz'])
                if region is not None:
                    self.select_region(region)
            self.task['region_id'] = self.grid.region
            self.fresh(now,True)
        else:
            self.task['room_session_id'] = self.rooms.room.session
        self.before=self.latest=self.packet
        self.goal=dict(self.packet['selected'] if room_goal is None else room_goal)
        self.task.update(goal=self.goal,epoch=self.packet['epoch'],before_stamp_ns=self.packet['stamp_ns'],
                         source_world_sha256=self.grid.sha,launched_sha256=self.launched)
        self.safe_segment()
        self.get_logger().info(f'Accepted single viewpoint {self.goal["id"]} for {token}')

    def safe_segment(self):
        if not self.clearance.reachable(self.pose['xyz'],[self.goal['xyz']])[0]:
            raise ValueError('same-room swept clearance rejected the segment')

    def tick(self):
        now=time.monotonic()
        token=self.status.get('auto_task_id')
        if self.rooms.tick(now):
            return
        try:
            if self.task and token!=self.task['task_id']:
                self.finish(False,self.status.get('auto_reason') or 'supervisor released authority')
            if not self.task:
                if (not token or token==self.last_id or not isinstance(token,str) or not re.fullmatch('[a-f0-9]{32}',token)
                    or not self.run or self.status.get('run_id')!=self.run or now-self.status_time>.45):
                    return
                self.start(token,now)
            self.fresh(now,False)
            self.tick_leg(now)
        except (ValueError,TypeError,KeyError,OSError) as exc:
            if self.task:self.finish(False,str(exc))

    def tick_leg(self, now):
        if self.packet['epoch']!=self.task['epoch']:raise ValueError('pose epoch changed')
        self.latest=self.packet
        self.safe_segment()
        timeout = self.limits['waypoint_timeout_s'] if self.task.get('room_session_id') else TIMEOUT
        if now-self.task['started']>timeout:
            raise ValueError('single waypoint timed out')
        p=self.pose
        position=np.asarray(p['xyz'])
        distance,dyaw=errors(position,p['yaw'],self.goal['xyz'],self.goal['yaw_rad'])
        if not self.trajectory or self.trajectory[-1][0]!=p['stamp']:
            self.trajectory.append((p['stamp'],*p['xyz'],p['yaw'],p['speed'],p['turn'],self.phase))
        limits = self.limits
        tolerance = limits['position_tolerance_m']
        yaw_tolerance = math.radians(limits['yaw_tolerance_deg'])
        align=distance<=tolerance
        stable=align and abs(dyaw)<=yaw_tolerance and p['speed']<limits['stable_speed_mps'] and p['turn']<limits['stable_yaw_rate_radps']
        if stable:
            if self.stable_since is None:self.stable_since=now
            if now-self.stable_since>=limits['settle_s'] and self.settled_stamp is None:
                self.settled_stamp=p['stamp']
                self.arrival_capture=self.packet
        else:
            self.settled_stamp=self.stable_since=self.arrival_capture=None
        self.phase='AUTO_OBSERVING' if self.settled_stamp is not None else 'AUTO_ALIGNING' if align else 'AUTO_NAVIGATING'
        if self.settled_stamp is not None and self.packet['stamp_ns']>self.settled_stamp:
            shot_dist,shot_yaw=errors(np.array(self.packet['exposure_xyz']),self.packet['exposure_yaw'],
                                       self.goal['xyz'],self.goal['yaw_rad'])
            if shot_dist<=tolerance and abs(shot_yaw)<=yaw_tolerance:
                self.finish(True,'fresh exposure and coverage recomputed at settled waypoint')
                return
        # Hover at arrival and turn about the body. If drift exceeds tolerance,
        # resume checked translation and require a new settling interval.
        velocity=track(position,p['attitude'],self.goal['xyz'],self.goal['yaw_rad'],align,limits['max_xy_mps'],limits['max_z_mps'],limits['max_yaw_radps'])
        if align:velocity[:3]=[0.,0.,0.]
        self.send(self.phase,velocity)

    def finish(self,success,reason, *, release=True):
        task=self.task
        in_room = bool(task.get('room_session_id'))
        if release:
            self.send('ROOM_HOLD' if in_room else 'STOP',reason=reason)
        self.task=None
        elapsed=time.monotonic()-task.pop('started')
        folder=OUTPUT/task['run_id']
        evidence=folder/task['task_id']
        if not in_room:
            evidence.mkdir(parents=True,exist_ok=False)
        p=self.pose
        distance=dyaw=None
        if self.goal and p and time.monotonic()-self.pose_time<=.35:
            distance,dyaw=errors(np.array(p['xyz']),p['yaw'],self.goal['xyz'],self.goal['yaw_rad'])
        task.update(success=success,reason=reason,duration_s=elapsed,
                    final_position_error_m=distance,final_yaw_error_deg=None if dyaw is None else math.degrees(dyaw),
                    expected_new_cells=self.goal['expected_new_cells'] if self.goal else None,
                    settled_stamp_ns=self.settled_stamp,coverage_before=None,coverage_after=None,
                    actual_new_cells=None,after_settling_new_cells=None,trajectory='trajectory.csv')
        task.update(trajectory_metrics(self.trajectory))
        if self.before is not None and self.latest is not None:
            before,after=self.before,self.latest
            task.update(eligible=before['eligible'],coverage_before=len(before['checked']),coverage_after=len(after['checked']),
                        actual_new_cells=len(set(after['checked'])-set(before['checked'])),after_stamp_ns=after['stamp_ns'],
                        after_state=after['state'],next_view_id=(after.get('selected') or {}).get('id'))
            if self.arrival_capture is not None:
                task['after_settling_new_cells']=len(set(after['checked'])-set(self.arrival_capture['checked']))
        self.goal = self.settled_stamp = self.stable_since = None
        self.phase = 'IDLE'
        if in_room:
            self.rooms.room.record_leg(task, self.trajectory, time.monotonic())
            return
        if self.before is not None and self.latest is not None:
            for label,packet in [('before',before),('after',after)]:
                file='coverage_'+label+'.png'
                coverage_png(evidence/file,self.grid,packet)
                (folder/file).write_bytes((evidence/file).read_bytes())
                write_json_atomic(evidence/(label+'.json'),packet)
        with (evidence/'trajectory.csv').open('x') as f:
            w=csv.writer(f);w.writerow(('stamp_ns','x_m','y_m','z_m','yaw_rad','linear_speed_mps','yaw_speed_radps','phase'));w.writerows(self.trajectory)
        write_json_atomic(evidence/'execution.json',task)
        summary=folder/'execution_summary.json'
        rows=json.loads(summary.read_text())['tasks'] if summary.exists() else []
        rows.append(task)
        write_json_atomic(summary,dict(run_id=task['run_id'],tasks=rows))
        csv_path=folder/'waypoint_execution.csv'
        with csv_path.open('a') as f:
            columns=['run_id','task_id','region_id','goal','expected_new_cells','duration_s','final_position_error_m',
                     'final_yaw_error_deg','success','reason','coverage_before','coverage_after','actual_new_cells','after_settling_new_cells']
            w=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore')
            if f.tell()==0:w.writeheader()
            w.writerow({**task,'goal':json.dumps(task.get('goal'))})
        self.get_logger().info(f'{task["task_id"]}: success={success}; {reason}')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Executor()
    try:
        while rclpy.ok():rclpy.spin_once(node,timeout_sec=.2)
    except KeyboardInterrupt:pass
    finally:
        node.rooms.shutdown()
        if node.task:node.finish(False,'executor shutdown')
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':main()
