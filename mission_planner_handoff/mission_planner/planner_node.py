"""Read-only MA52 inspection node. It consumes accepted detector exposures."""
import argparse
import json
from pathlib import Path
import re
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
from target_mapping.geometry import camera_pose, ray
from target_mapping.replay_3d_bearings import recorded_markers
from keybord_control.common import write_json_atomic
from keybord_control.supervisor import STATUS_QOS
from .demo import dump, snapshot
from .inputs import verify_run, recorded_frames
from .observation_map import Observation
from .region_map import RegionMap, ROOT, FRAME
from .room_coverage import RoomCoverage
from .rviz_visualizer import Layers
from .viewpoint_planner import Planner, DecisionLog
from .waypoint_geometry import Clearance, SOURCE



def stream_stale(now,last_valid,limit):
    """True when no valid exposure has arrived for longer than limit seconds (wall clock)."""
    return now-last_valid>limit

class Inspection(Node):
    def __init__(self,args):
        super().__init__('mission_planner_inspection')
        world_path = getattr(args, 'world_path', None)
        m=RegionMap(world_path=world_path); self.p=Planner(m);self.layers=Layers(self,m,live=not bool(args.snapshot))
        self.out=args.out;self.log=None;self.run=None;self.epoch=None;self.last=0.;self.last_stamp=None
        self.active=False;self.launched=None;self.last_valid=0.;self.policy=args.policy;self.last_decision=None
        if args.snapshot:
            s=json.loads(args.snapshot.read_text())
            if s['world_sha256']!=m.sha or s['region']!=m.region:
                raise ValueError('snapshot map mismatch')
            self.p.obs.checked[s['checked']]=True;self.p.obs.occluded[s['occluded']]=True
            self.layers.display(self.p.obs,s['decision'],'REPLAY '+s['decision'].get('source','OFFLINE_INITIAL'))
            if s.get('recorded_image'):
                self.replay_rays(m,s)
            return
        self.max_travel=args.max_travel
        self.clearance=Clearance(m)
        self.room_models={m.region:(self.p,self.clearance)}
        self.coverage=None
        self.stream=None
        self.retired_streams=set()
        self.view_pub=self.create_publisher(String,'/mission_planner/live_viewpoint',5)
        self.log=DecisionLog(self.out)
        dump(self.out/'parameters.json',{'map':str(m.world),'source_sha256':m.sha,'config':m.cfg,'K_reference':m.k.tolist()})
        self.create_subscription(String,'/manual_control/drone_0/run_info',self.info,STATUS_QOS)
        self.create_subscription(String,'/target_mapping/inspection_frame',self.frame,10)
        self.create_timer(1.,self.watchdog)
        self.pause('WAITING FOR VERIFIED EXPOSURE')

    def replay_rays(self,m,s):
        # Dedicated offline ROS domain. Verify the original saved exposure
        # again before reusing the existing RViz bearing-only representation.
        from os import environ
        if environ.get('ROS_DOMAIN_ID')!='76':
            raise ValueError('recorded bearings require the isolated snapshot domain 76')
        path=Path(s['recorded_image']).resolve()
        if not path.is_relative_to(ROOT/'raw_photo') or path.parent.name!='images':
            raise ValueError('unknown replay image source')
        folder=path.parent.parent
        valid=next((f for f,_ in recorded_frames(m,folder) if f and f['image']==str(path)),None)
        if valid is None or (valid['stamp'],valid['run_id'])!=(s['decision']['stamp_ns'],s['decision']['run_id']):
            raise ValueError('replay exposure identity mismatch')
        relative=path.relative_to(folder).as_posix()
        rec=next(r for r in map(json.loads,(folder/'metadata.jsonl').read_text().splitlines()) if r['filename']==relative)
        camera_pose_fn = getattr(m, 'camera_pose', camera_pose)
        origin,rot=camera_pose_fn(valid['position'],valid['quaternion'])
        rows=[]
        for i,b in enumerate(rec['yolo']['result']['detections']):
            pixel=[(b['x1']+b['x2'])/2,(b['y1']+b['y2'])/2]
            rows.append(dict(camera_xyz_m=json.dumps(origin.tolist()),track_id=f"frame-{i+1}",
                             ray_world_unit=json.dumps(ray(pixel,m.k,rot).tolist())))
        array=recorded_markers(getattr(m, 'frame_id', FRAME),rows)
        pub=self.create_publisher(MarkerArray,'/target_mapping/markers',10)
        def publish():
            for marker in array.markers:
                marker.header.stamp=self.get_clock().now().to_msg()
                marker.lifetime.sec=2
            pub.publish(array)
        self.create_timer(.5,publish)

    def pause(self,reason):
        eligible=int(self.p.m.free.sum())
        decision=dict(selected=None,state='DEFERRED',coverage=float(self.p.obs.checked.sum()/max(1,eligible)),
                      frame_id=getattr(self.p.m, 'frame_id', FRAME),
                      map_source=getattr(self.p.m, 'map_source', 'sdf_debug'),region_id=self.p.m.region,
                      run_id=self.run,source_world_sha256=self.p.m.sha,reason=reason)
        self.p.obs.occluded.fill(False)
        self.layers.display(self.p.obs,decision,'LIVE '+reason)
        self.view_pub.publish(String(data=json.dumps(decision)))
        write_json_atomic(self.out/'next_viewpoint.json',decision)
        with (self.out/'status_events.jsonl').open('a') as f:
            f.write(json.dumps({**decision,'last_input_stamp_ns':self.last_stamp})+'\n')
        self.active=False;self.last_decision=None

    def info(self,msg):
        try:
            info=json.loads(msg.data)
            key=(info['run_id'],info['world']['launched_file_sha256'])
            if key==(self.run,self.launched):
                return
            launched=verify_run(self.p.m,info,live=True)
        except (ValueError,TypeError,KeyError,OSError) as exc:
            if self.run is not None:
                self.run=None;self.p.obs=Observation(self.p.m);self.pause('UNVERIFIED WORLD')
            self.get_logger().warning(str(exc),throttle_duration_sec=5.);return
        self.run,self.launched=info['run_id'],launched
        self.epoch=self.stream=self.coverage=self.last_stamp=None
        self.retired_streams.clear()
        self.p.obs=Observation(self.p.m);self.pause('WAITING FOR EXPOSURE')
        dump(self.out/'verified_world.json',dict(run_id=self.run,source=str(self.p.m.world),sha256=self.p.m.sha,
            launched=info['world']['launched_file'],launched_sha256=launched,camera=info['world']['fixed_camera']))

    def resume_room(self, region, stream, epoch):
        """Revisit only the checkpoint for this verified world, room and pose reference."""
        if region not in self.room_models:
            room = self.p.m.for_region(region)
            self.room_models[region] = Planner(room),Clearance(room)
        planner,clearance = self.room_models[region]
        archive = RoomCoverage(ROOT/'mission_planner/outputs/auto_room_runs',planner.m,
                               self.run,self.launched,stream,epoch)
        obs = Observation(planner.m)
        archive.restore(obs)
        planner.obs = obs
        if self.stream and self.stream != stream:
            self.retired_streams.add(self.stream)
        last_seen = self.last_stamp if (stream,epoch) == (self.stream,self.epoch) else 0
        self.stream,self.epoch,self.coverage = stream,epoch,archive
        self.p,self.clearance = planner,clearance
        self.last_stamp = max(obs.stamp,last_seen or 0)
        self.last = 0.
        self.last_decision = self.log.previous = None
        self.layers.set_map(planner.m)
        catalog = self.out/f'candidate_catalog_room_{region}.json'
        if not catalog.exists():
            dump(catalog,dict(region_id=region,world_sha256=planner.m.sha,
                views=[dict(id=j,xyz=planner.positions[i].tolist(),yaw_rad=yaw) for j,(i,yaw) in enumerate(planner.views)],
                rejected_static_positions=planner.rejected_positions.tolist(),
                rejection='body clearance at room bounds, ceiling, or static environment boxes; all yaw samples at position excluded',
                yaw_step_deg=planner.m.cfg['yaw_step_deg']))

    def frame(self,msg):
        now=time.monotonic()
        try:
            f=json.loads(msg.data)
            if not self.run or f['run_id']!=self.run:
                return
            stream,epoch=f['pose_stream_id'],f['epoch']
            if (not isinstance(stream,str) or not re.fullmatch(r'[a-f0-9]{32}', stream)
                    or type(epoch) is not int or epoch<0 or stream in self.retired_streams
                    or (self.stream==stream and self.epoch is not None and epoch<self.epoch)):
                raise ValueError('invalid or retired pose reference')
            if type(f['count']) is not int or f['count'] < 0:
                raise ValueError('invalid detection count')
            if type(f['stamp']) is not int or f['stamp'] <= 0:
                raise ValueError('invalid exposure timestamp')
            if ((stream,epoch)==(self.stream,self.epoch) and self.last_stamp and
                    f['stamp'] <= self.last_stamp):
                # Delayed, older-room exposures must not switch either the map
                # or its coverage reference back across a manually crossed door.
                return
            pos=np.asarray(f['position'],float)
            if pos.shape!=(3,) or not np.isfinite(pos).all():
                raise ValueError('invalid exposure position')
            region=self.p.m.region_at(pos)
            if region is None:
                raise ValueError('OUT_OF_REGION')
            if self.coverage is None or (stream,epoch,region)!=(self.stream,self.epoch,self.p.m.region):
                f['age_s']=now-f['received_monotonic']
                self.p.obs.validate_exposure(f)
                self.resume_room(region,stream,epoch)
            if self.last_stamp and f['stamp'] <= self.last_stamp:
                raise ValueError('repeated or rewound exposure within same pose epoch')
            if now-self.last < .9:
                return
            f.update(source=SOURCE,age_s=time.monotonic()-f['received_monotonic'],launched_sha256=self.launched)
            added=self.p.obs.update(f)
            audit=self.coverage.record(self.p.obs,f)
            self.last_stamp=f['stamp']
        except (KeyError,TypeError,ValueError,OSError) as exc:
            if self.active:self.pause(str(exc))
            self.get_logger().warning(str(exc),throttle_duration_sec=5.)
            return
        self.last=self.last_valid=now;self.active=True
        # Refresh valid receipt time on stationary frames, but avoid logging
        # hundreds of identical candidate tables while the operator is hovering.
        pos=np.array(f['position'])
        rot=Rotation.from_quat(f['quaternion'])
        previous=self.last_decision
        changed=(previous is None or added or np.linalg.norm(pos-previous[0])>=.08
                 or (previous[1].inv()*rot).magnitude()>=.06
                 or not np.array_equal(previous[3],self.p.obs.occluded) or now-previous[2]>=10)
        # The AUTO_ROOM budget starts with H; time previously spent hovering or in
        # another room must not exhaust a new mission's planning horizon.
        d,table=self.p.decide(pos,f['stamp'],self.policy,clearance=self.clearance,
                              max_travel=self.max_travel,enforce_budget=False)
        if changed:
            self.last_decision=(pos,rot,now,self.p.obs.occluded.copy())
        self.log.write(d,table,f,added,write_latest=False)
        packet={**d,**audit,'source':SOURCE,'pose_source':'gazebo_ground_truth','run_id':self.run,
                'input_launched_sha256':self.launched,'epoch':self.epoch,
                'exposure_monotonic':f['received_monotonic'],
                'valid_until_monotonic':f['received_monotonic']+self.p.m.cfg['auto_room']['exposure_max_age_s'],
                'exposure_xyz':pos.tolist(),
                'exposure_yaw':float(rot.as_euler('xyz')[2]),
                'checked':np.flatnonzero(self.p.obs.checked).tolist(),
                'occluded':np.flatnonzero(self.p.obs.occluded).tolist(),
                'eligible':int(self.p.m.free.sum()),'frame_new_cells':int(added),
                'candidates':table,'candidates_file':str(Path(self.log.candidates.name).resolve()),
                'candidate_sequence':self.log.sequence,
                'candidate_catalog':str((self.out/f'candidate_catalog_room_{region}.json').resolve())}
        self.view_pub.publish(String(data=json.dumps(packet)))
        write_json_atomic(self.out/'next_viewpoint.json',packet)
        self.layers.display(self.p.obs,packet,f['source'])
        if changed:
            write_json_atomic(self.out/'last_observation_snapshot.json',snapshot(self.p,{**d,'source':f['source']}))

    def watchdog(self):
        if self.active and stream_stale(time.monotonic(),self.last_valid,
                                         self.p.m.cfg['auto_room'].get('exposure_stream_stale_s',8.)):
            self.pause('EXPOSURE STREAM STALE')

    def close(self):
        if self.log:
            self.pause('PLANNER STOPPED')
            self.log.close()
        self.layers.clear()


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path)
    ap.add_argument('--snapshot',type=Path)
    ap.add_argument('--policy',choices=['search_priority','coverage_only'],default='search_priority')
    ap.add_argument('--max-travel',type=float,help='optional same-room radius for a short live pilot (m)')
    a=ap.parse_args()
    if a.max_travel is not None and not 0<a.max_travel<=10:ap.error('invalid pilot radius')
    if not a.snapshot and not a.out:ap.error('live mode needs a new --out directory')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=Inspection(a)
    try:
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.25)
    except KeyboardInterrupt:pass
    finally:n.close();n.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
