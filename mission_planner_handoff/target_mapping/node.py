#!/usr/bin/env python3
"""Independent bearing/VO pilot. No control publishers and no TF broadcasters."""
import argparse, csv, hashlib, json, math, os, sys, time
from pathlib import Path
from dataclasses import dataclass
import uuid
import numpy as np
import cv2
from PIL import Image as PILImage
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment,stamp_to_ns
apply_project_environment()
# Optional explicit isolation for recorded-message tests; normal project domain
# remains untouched. Never use a replay publisher on the live domain.
if 'TARGET_MAPPING_ROS_DOMAIN_ID' in os.environ:
    domain=int(os.environ['TARGET_MAPPING_ROS_DOMAIN_ID'])
    if not 0 <= domain <= 232: raise ValueError('invalid isolated ROS domain')
    os.environ['ROS_DOMAIN_ID']=str(domain)
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import Point,PoseStamped,TransformStamped
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import String
from keybord_control.capture_gui import decode_image,PoseSample,match_pose,STATUS_QOS
from keybord_control.yolo_detector import LatestFrameDetector,DEFAULT_WEIGHTS
from target_mapping.geometry import camera_pose,ray
from target_mapping.tracking import associate
from target_mapping.vo import TwoView

@dataclass
class Frame:
    stamp_ns:int; frame_id:str; width:int; height:int; image:object; received_monotonic:float

def iou(a,b):
    ix=max(0,min(a[2],b[2])-max(a[0],b[0]));iy=max(0,min(a[3],b[3])-max(a[1],b[1]));inter=ix*iy
    area=lambda x:max(0,x[2]-x[0])*max(0,x[3]-x[1])
    return inter/max(area(a)+area(b)-inter,1e-9)

def pnt(x):
    p=Point();p.x,p.y,p.z=map(float,x);return p

class Pilot(Node):
 def __init__(self,cfg,mode,run):
    super().__init__('target_mapping_pilot');self.cfg=cfg;self.mode=mode;self.run=run;self.run.mkdir(parents=True,exist_ok=True)
    if any((self.run/name).exists() for name in ('target_observations.csv','vo_diagnostic.jsonl')):
        raise FileExistsError('run directory already contains observations; choose a new --run-dir')
    if mode=='SLAM_POSE' and (not cfg.get('slam_verified') or cfg.get('slam_pose_topic')=='unavailable' or not cfg.get('slam_pose_frame') or not cfg.get('slam_child_frame')):
        raise RuntimeError('SLAM_POSE is disabled until metric 6-DoF, timestamp and frame publishers are independently verified and configured')
    self.frame=cfg['debug_frame'] if mode=='SIM_POSE_DEBUG' else cfg.get('slam_pose_frame','vo_diagnostic')
    # A private identity anchor makes RViz aware of the debug frame. This does
    # not connect Gazebo coordinates to SLAM map/odom or touch existing TFs.
    if mode=='SIM_POSE_DEBUG':
        self.anchor=StaticTransformBroadcaster(self);t=TransformStamped()
        t.header.stamp=self.get_clock().now().to_msg();t.header.frame_id=self.frame
        t.child_frame_id='target_mapping/debug_anchor';t.transform.rotation.w=1.0
        self.anchor.sendTransform(t)
    self.k=None;self.samples=[];self.path=[];self.tracks={};self.nextid=1;self.last_stamp=None;self.last_image=None;self.latest_pose=None;self.vo=TwoView(cfg);self.seen_manual=set();self.current_run=None
    self.manual_versions={};self.manual_watermarks={};self.manual_epoch_blocked=False;self.human_marker_ids={};self.human_marker_owners={};self.active_human_ids=set()
    detector_weights=Path(os.environ.get('TARGET_MAPPING_WEIGHTS', str(DEFAULT_WEIGHTS))).expanduser().resolve()
    self.detector=LatestFrameDetector(detector_weights,.25,640,'auto',4.0)
    self.create_subscription(Image,cfg['image_topic'],self.image,qos_profile_sensor_data)
    self.create_subscription(CameraInfo,cfg['camera_info_topic'],self.info,qos_profile_sensor_data)
    if mode=='SIM_POSE_DEBUG':self.create_subscription(String,'/manual_control/drone_0/run_info',self.runinfo,STATUS_QOS)
    if mode!='VO_DIAGNOSTIC':self.create_subscription(Odometry,cfg['sim_pose_topic'] if mode=='SIM_POSE_DEBUG' else cfg['slam_pose_topic'],self.pose,qos_profile_sensor_data)
    self.pub=self.create_publisher(MarkerArray,cfg['markers_topic'],10);self.pathpub=self.create_publisher(RosPath,cfg['path_topic'],10)
    self.human_pub=self.create_publisher(MarkerArray,cfg.get('human_markers_topic','/target_mapping/detected_humans'),10)
    self.vopub=self.create_publisher(String,cfg['vo_topic'],10);self.obspub=self.create_publisher(String,cfg['observation_topic'],10)
    self.coverage_pub=self.create_publisher(String,'/target_mapping/inspection_frame',10)
    self.coverage_epoch=0
    # Runtime counters make camera/pose/detector/exposure stalls diagnosable
    # without inferring mapping health from the separate capture GUI process.
    self.diag={'camera_rx':0,'pose_rx':0,'detector_results':0,'pose_matches':0,
               'inspection_tx':0,'last_camera_stamp_ns':None,'last_pose_stamp_ns':None,
               'last_detector_stamp_ns':None,'last_inspection_stamp_ns':None}
    self.pose_stream_id=uuid.uuid4().hex
    self.log=(self.run/'target_observations.csv').open('w',newline='',encoding='utf8');self.writer=csv.DictWriter(self.log,fieldnames=['image_stamp_ns','image_frame_id','pose_source','pose_match','track_id','state','pixel_x','pixel_y','bbox_xyxy','camera_xyz_m','ray_world_unit','method','result_xyz_m','confidence','note']);self.writer.writeheader();self.log.flush()
    self.volog=(self.run/'vo_diagnostic.jsonl').open('w',encoding='utf8');self.timer=self.create_timer(.1,self.tick)
    self.diag_timer=self.create_timer(2.,self.report_health)
    self.get_logger().info(f'{mode} frame={self.frame}; no motion commands or existing TF edges published; bearing length is display only')
 def runinfo(self,m):
    try:
        info=json.loads(m.data);run=info['run_id'];world=info['world'];camera=world['fixed_camera']
        expected_sha = self.cfg.get('world_sha256', '45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e')
        expected_camera = self.cfg.get('camera_pose_xyz_rpy', [.2,0,-.02,0,0,0])
        if (info['pose_source']!='gazebo_ground_truth' or world['source_sha256']!=expected_sha
                or not np.allclose(camera['pose_xyz_rpy'], expected_camera, atol=1e-6)):
            raise ValueError('unexpected scene or camera')
        if self.current_run is not None and run!=self.current_run:
            self.samples.clear();self.tracks.clear();self.path.clear();self.latest_pose=None;self.vo=TwoView(self.cfg);self.detector.reset();self.last_stamp=None;self.seen_manual.clear();self.manual_versions.clear();self.manual_watermarks.clear();self.manual_epoch_blocked=False
        self.current_run=run
    except (ValueError,KeyError,TypeError):
        self.current_run=None;self.samples.clear();self.tracks.clear();self.path.clear();self.latest_pose=None;self.manual_epoch_blocked=True
 def info(self,m):
    k=np.array(m.k).reshape(3,3)
    if m.header.frame_id!='drone_0/camera_optical_frame' or m.width!=640 or m.height!=480 or not np.all(np.isfinite(k)) or k[0,0]<=0 or k[1,1]<=0 or any(abs(d)>1e-7 for d in m.d):
        self.k=None;self.get_logger().error('Unsupported CameraInfo: expected optical frame, calibrated K, 640x480 and zero D');return
    self.k=k
 def pose(self,m):
    if self.mode=='SIM_POSE_DEBUG' and self.current_run is None:return
    st=stamp_to_ns(m.header.stamp);p=m.pose.pose.position;q=m.pose.pose.orientation
    pos=np.array([p.x,p.y,p.z]);quat=np.array([q.x,q.y,q.z,q.w]);norm=np.linalg.norm(quat)
    if st<=0 or not np.all(np.isfinite(pos)) or not np.all(np.isfinite(quat)) or not .9<norm<1.1:return
    if self.mode=='SLAM_POSE' and (m.header.frame_id!=self.cfg['slam_pose_frame'] or m.child_frame_id!=self.cfg['slam_child_frame']):return
    if self.samples and (st < self.samples[-1].stamp_ns-100_000_000 or np.linalg.norm(pos-self.samples[-1].position)>1.0):
        self.get_logger().warning('pose clock reset or >1m jump: clearing pose history, tracks and path');self.samples.clear();self.tracks.clear();self.path.clear();self.vo=TwoView(self.cfg);self.manual_epoch_blocked=True;self.coverage_epoch+=1
    self.diag['pose_rx']+=1;self.diag['last_pose_stamp_ns']=st
    sample=PoseSample(st,pos,quat,m.header.frame_id,m.child_frame_id,time.monotonic())
    if self.samples and st<=self.samples[-1].stamp_ns:return
    self.samples.append(sample);self.samples=self.samples[-250:];self.latest_pose=sample
    if not self.path or np.linalg.norm(pos-np.array([self.path[-1].pose.position.x,self.path[-1].pose.position.y,self.path[-1].pose.position.z]))>.04:
        ps=PoseStamped();ps.header.frame_id=self.frame;ps.header.stamp=m.header.stamp;ps.pose=m.pose.pose;self.path.append(ps);self.path=self.path[-1000:]
 def image(self,m):
    if m.header.frame_id!='drone_0/camera_optical_frame':return
    st=stamp_to_ns(m.header.stamp)
    if st<=0:return
    if self.last_image is not None and st<self.last_image-100_000_000:
        self.tracks.clear();self.samples.clear();self.path.clear();self.vo=TwoView(self.cfg);self.detector.reset();self.last_stamp=None;self.manual_epoch_blocked=True;self.coverage_epoch+=1
    self.last_image=st;self.diag['camera_rx']+=1;self.diag['last_camera_stamp_ns']=st
    try:im=decode_image(m)
    except ValueError as e:self.get_logger().warning(str(e));return
    self.detector.submit(Frame(st,m.header.frame_id,m.width,m.height,im,time.monotonic()))
 def marker(self,typ,ns,id,xyz=(0,0,0)):
    m=Marker();m.header.frame_id=self.frame;m.header.stamp=self.get_clock().now().to_msg();m.ns=ns;m.id=id;m.type=typ;m.action=Marker.ADD;m.pose.position=pnt(xyz);m.pose.orientation.w=1.;m.color.a=1.;m.lifetime.sec=2;return m
 def human_marker_id(self,track_id):
    key=str(track_id)
    if key not in self.human_marker_ids:
        candidate=int(key) if key.isascii() and key.isdecimal() and len(key)<=10 and int(key)<=2147483647 else int.from_bytes(hashlib.blake2s(key.encode(),digest_size=4).digest(),'big') & 0x7fffffff
        while candidate in self.human_marker_owners and self.human_marker_owners[candidate]!=key:candidate=(candidate+1)&0x7fffffff
        self.human_marker_ids[key]=candidate;self.human_marker_owners[candidate]=key
    return self.human_marker_ids[key]
 def tick(self):
    snapshot=self.detector.snapshot()
    if snapshot:
        f,result=snapshot
        if f.stamp_ns!=self.last_stamp:
            self.last_stamp=f.stamp_ns;self.diag['detector_results']+=1
            self.diag['last_detector_stamp_ns']=f.stamp_ns;self.process_frame(f,result)
    if self.mode=='VO_DIAGNOSTIC':return
    markers=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;markers.markers.append(clear)
    now=time.monotonic()
    if self.latest_pose is not None and now-self.latest_pose.received_monotonic<self.cfg['track_stale_s']:
        s=self.latest_pose;m=self.marker(Marker.ARROW,'vehicle',0,s.position);m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w=map(float,s.quaternion);m.scale.x=.6;m.scale.y=.08;m.scale.z=.08;m.color.g=1.;m.color.b=.4;markers.markers.append(m)
    for tid,t in list(self.tracks.items()):
        age=now-t['received']
        if age>20:
            del self.tracks[tid];continue
        origin=t['origin'];end=origin+self.cfg['ray_display_length_m']*t['ray'];line=self.marker(Marker.LINE_LIST,'bearing',tid);line.points=[pnt(origin),pnt(end)];line.scale.x=.025;line.color.r=1.;line.color.g=.48;markers.markers.append(line)
        state='BEARING_ONLY' if age<=self.cfg['track_stale_s'] else 'STALE'
        if state=='STALE':markers.markers.pop()
        text=self.marker(Marker.TEXT_VIEW_FACING,'label',tid,end);text.text=f"#{tid} {state}\nz unknown | n={t['count']}\nray length arbitrary | {self.mode}";text.scale.z=.17
        if state=='STALE':text.color.r=text.color.g=text.color.b=.55
        else:text.color.r=text.color.g=1.
        markers.markers.append(text)
    # Operator-produced diagnostics are separate from automatic bbox tracks.
    # The result is always TENTATIVE and is not treated as an independently
    # verified person association or a ground-truth body centre.
    manual={};timeout=float(self.cfg.get('localized_target_timeout_s',60.0))
    for path in sorted((self.run/'manual_results').glob('*.json')):
        try:
            value=json.loads(path.read_text());xyz=np.asarray(value['point_xyz_m'],float)
            if self.current_run is None or self.manual_epoch_blocked or value['method']!='MANUAL_CORRESPONDENCE' or value['state']!='TENTATIVE' or value.get('position_semantics')!='visible_surface_proxy' or value['pose_source']!=self.mode or value.get('run_id')!=self.current_run or xyz.shape!=(3,) or not np.all(np.isfinite(xyz)):continue
            stamp=int(value['observations'][-1]['image_stamp_ns'])
            if self.last_image is not None and (stamp>self.last_image+75_000_000 or self.last_image-stamp>int(timeout*1e9)):continue
            file_stat=path.stat();version=(file_stat.st_mtime_ns,file_stat.st_size)
            if path not in self.manual_versions or self.manual_versions[path][0]!=version:
                self.manual_versions[path]=(version,now);self.seen_manual.discard(str(path))
            if now-self.manual_versions[path][1]>timeout:continue
            key=str(value['track_id']);previous=manual.get(key)
            if (stamp,version[0])<self.manual_watermarks.get(key,(0,0)):continue
            if previous is None or (stamp,version[0])>previous[:2]:manual[key]=(stamp,version[0],value)
            if str(path) not in self.seen_manual:
                o=value['observations'][-1];row={'image_stamp_ns':o['image_stamp_ns'],'image_frame_id':'drone_0/camera_optical_frame','pose_source':self.mode,'pose_match':json.dumps(o['pose_match']),'track_id':'manual:'+str(value['track_id']),'state':'TENTATIVE','pixel_x':o['pixel_xy'][0],'pixel_y':o['pixel_xy'][1],'bbox_xyxy':'','camera_xyz_m':'','ray_world_unit':'','method':'MANUAL_CORRESPONDENCE','result_xyz_m':json.dumps(value['point_xyz_m']),'confidence':'','note':'visible_surface_proxy; 2 views; manual match; uncalibrated uncertainty'}
                self.writer.writerow(row);self.log.flush();msg=String();msg.data=json.dumps(row);self.obspub.publish(msg);self.seen_manual.add(str(path))
        except (ValueError,KeyError,OSError,IndexError,TypeError,OverflowError):continue
    human_markers=MarkerArray();current_ids=set()
    for tid,(stamp,version_time,value) in sorted(manual.items()):
        self.manual_watermarks[tid]=(stamp,version_time)
        xyz=value['point_xyz_m'];marker_id=self.human_marker_id(tid);current_ids.add(marker_id)
        m=self.marker(Marker.SPHERE,'detected_humans',marker_id,xyz);m.scale.x=m.scale.y=m.scale.z=.20;m.color.r=1.;m.color.g=0.;m.color.b=0.;m.color.a=1.;human_markers.markers.append(m)
    for marker_id in self.active_human_ids-current_ids:
        m=self.marker(Marker.SPHERE,'detected_humans',marker_id);m.action=Marker.DELETE;human_markers.markers.append(m)
    self.active_human_ids=current_ids;self.human_pub.publish(human_markers)
    self.pub.publish(markers);path=RosPath();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg();path.poses=self.path;self.pathpub.publish(path)
 def process_frame(self,f,result):
    if self.k is None or result.get('image_timestamp_ns')!=f.stamp_ns:return
    boxes=[b for b in result.get('detections',[]) if b.get('class_id')==0]
    vo,preview=self.vo.process(np.asarray(f.image.convert('RGB'))[:,:,::-1].copy(),self.k,boxes)
    vo.update(image_stamp_ns=f.stamp_ns,image_frame_id=f.frame_id,mode='VO_DIAGNOSTIC');self.volog.write(json.dumps(vo)+'\n');self.volog.flush();msg=String();msg.data=json.dumps(vo);self.vopub.publish(msg)
    if preview is not None and not (self.run/'vo_matches.png').exists():cv2.imwrite(str(self.run/'vo_matches.png'),preview)
    if self.mode=='VO_DIAGNOSTIC':return
    if self.mode=='SIM_POSE_DEBUG' and self.current_run is None:
        self.record(f,None,None,None,None,'verified simulator run information unavailable');return
    match=match_pose(self.samples,f.stamp_ns,self.cfg['max_pose_delta_s'])
    if match is None or time.monotonic()-f.received_monotonic>2:
        self.record(f,None,None,None,None,'pose unavailable or frame stale');return
    self.diag['pose_matches']+=1
    origin,rot=camera_pose(match.position,match.quaternion,self.cfg['camera_translation_base_m'],
                           self.cfg.get('camera_mount_rpy',(0.,0.,0.)));now=time.monotonic()
    # Mutual unique, shape-and-world-bearing association. Ambiguity is retained;
    # no metric-distance-only person merge and no geometric depth claim.
    active={i:t for i,t in self.tracks.items() if now-t['received']<=self.cfg['track_timeout_s']}
    bb=[[float(b[k]) for k in ('x1','y1','x2','y2')] for b in boxes]
    pixels=[np.array([(b[0]+b[2])/2,(b[1]+b[3])/2]) for b in bb]
    dirs=[ray(p,self.k,rot) for p in pixels]
    assignments=associate(bb,dirs,active,self.cfg)
    frame_tracks=[]
    for j,b in enumerate(boxes):
        kind,tid=assignments[j]
        if kind=='ambiguous':
            self.record(f,match,None,pixels[j],b,'multiple plausible associations: withheld',origin,dirs[j],state='ASSOCIATION_AMBIGUOUS');continue
        if kind=='new':
            tid=self.nextid;self.nextid+=1;self.tracks[tid]={'count':0}
        pix=pixels[j];direction=dirs[j]
        t=self.tracks[tid];t.update(bbox=bb[j],origin=origin,ray=direction,received=now,count=t['count']+1)
        frame_tracks.append(tid)
        self.record(f,match,tid,pix,b,'approximate bbox-center bearing; no measured depth',origin,direction)
    # Only publish identities actually associated in this exposure. These are
    # audit fields; neither bearings nor class detections drive coverage scores.
    if (self.mode=='SIM_POSE_DEBUG' and self.coverage_pub.get_subscription_count()
        and result.get('status')=='COMPLETE' and match.frame_id=='map' and match.child_frame_id=='drone_0'):
        inspection=dict(run_id=self.current_run,epoch=self.coverage_epoch,pose_stream_id=self.pose_stream_id,
                        stamp=f.stamp_ns,received_monotonic=f.received_monotonic,optical_frame=f.frame_id,
                        K=self.k.tolist(),position=match.position.tolist(),quaternion=match.quaternion.tolist(),
                        match=match.details,status='COMPLETE',count=len(boxes), observed_track_ids=frame_tracks,
                        tracking_log=str((self.run/'target_observations.csv').resolve()),
                        confirmed_ids=[i for i in frame_tracks if self.tracks[i].get('state')=='CONFIRMED_GEOMETRY'])
        self.coverage_pub.publish(String(data=json.dumps(inspection)))
        self.diag['inspection_tx']+=1;self.diag['last_inspection_stamp_ns']=f.stamp_ns
 def report_health(self):
    detector=self.detector.metrics()
    self.get_logger().info('MAPPING_HEALTH '+json.dumps({**self.diag,'detector_status':detector['status'],
        'detector_error':detector['error'],'detector_completed':detector['completed_frames'],
        'detector_pending':detector['pending_frames'],'inspection_subscribers':self.coverage_pub.get_subscription_count()},
        separators=(',',':')))
 def record(self,f,match,tid,pix,b,note,origin=None,direction=None,state=None):
    row={'image_stamp_ns':f.stamp_ns,'image_frame_id':f.frame_id,'pose_source':self.mode,'pose_match':json.dumps(match.details) if match else 'unavailable','track_id':tid,'state':state or ('BEARING_ONLY' if tid else 'POSE_UNAVAILABLE'),'pixel_x':pix[0] if pix is not None else '', 'pixel_y':pix[1] if pix is not None else '', 'bbox_xyxy':json.dumps([b[k] for k in ('x1','y1','x2','y2')]) if b else '', 'camera_xyz_m':json.dumps(origin.tolist()) if origin is not None else '', 'ray_world_unit':json.dumps(direction.tolist()) if direction is not None else '', 'method':'bbox_center_bearing_only','result_xyz_m':'','confidence':b['confidence'] if b else '', 'note':note}
    self.writer.writerow(row);self.log.flush();msg=String();msg.data=json.dumps(row);self.obspub.publish(msg)
 def close(self):
    if rclpy.ok():
        clear=Marker();clear.action=Marker.DELETEALL;msg=MarkerArray();msg.markers.append(clear);self.pub.publish(msg)
        self.human_pub.publish(msg)
        path=RosPath();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg();self.pathpub.publish(path)
    self.detector.close();self.log.close();self.volog.close()

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--mode',choices=['SIM_POSE_DEBUG','SLAM_POSE','VO_DIAGNOSTIC'],default='SIM_POSE_DEBUG');ap.add_argument('--config',type=Path,default=ROOT/'target_mapping/config.json');ap.add_argument('--run-dir',type=Path,required=True);a=ap.parse_args();cfg=json.loads(a.config.read_text());rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=None
 try:node=Pilot(cfg,a.mode,a.run_dir);rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
    if node:node.close();node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
