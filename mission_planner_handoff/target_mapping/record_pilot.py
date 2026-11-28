#!/usr/bin/env python3
"""Save at most 12 audited pilot frames while an operator flies; no commands."""
import argparse,json,time,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment,stamp_to_ns
apply_project_environment()
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import numpy as np
from keybord_control.capture_gui import decode_image,PoseSample,match_pose,STATUS_QOS
class Recorder(Node):
 def __init__(self,out):
  super().__init__('target_mapping_evidence_recorder');self.out=out;out.mkdir(parents=True,exist_ok=True);(out/'images').mkdir(exist_ok=True)
  if (out/'metadata.jsonl').exists() and (out/'metadata.jsonl').stat().st_size:raise FileExistsError('Refusing to overwrite pilot evidence')
  self.log=(out/'metadata.jsonl').open('w');self.samples=[];self.pending=None;self.saved=0;self.next=0;self.run_info=None
  self.create_subscription(String,'/manual_control/drone_0/run_info',self.runinfo,STATUS_QOS)
  self.create_subscription(Image,'/drone_0/image',self.image,qos_profile_sensor_data);self.create_subscription(Odometry,'/evaluation/drone_0/ground_truth',self.pose,qos_profile_sensor_data);self.create_timer(.1,self.tick)
 def runinfo(self,m):
  try:
   info=json.loads(m.data)
   if info['pose_source']=='gazebo_ground_truth' and info['world']['source_sha256']=='45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e' and info['world']['fixed_camera']['pose_xyz_rpy']==[.2,0.,-.02,0.,0.,0.]:self.run_info=info
  except (ValueError,KeyError,TypeError):self.run_info=None
 def image(self,m):
  if self.pending is None and self.saved<12 and self.run_info and self.samples and self.samples[-1].position[2]>.5 and time.monotonic()>=self.next and m.header.frame_id=='drone_0/camera_optical_frame':
   try:self.pending=(m,decode_image(m),time.monotonic())
   except ValueError:pass
 def pose(self,m):
  p=m.pose.pose.position;q=m.pose.pose.orientation;st=stamp_to_ns(m.header.stamp)
  s=PoseSample(st,np.array([p.x,p.y,p.z]),np.array([q.x,q.y,q.z,q.w]),m.header.frame_id,m.child_frame_id,time.monotonic())
  if np.all(np.isfinite(s.position)) and .9<np.linalg.norm(s.quaternion)<1.1 and (not self.samples or st>self.samples[-1].stamp_ns):self.samples.append(s);self.samples=self.samples[-100:]
 def tick(self):
  if not self.pending:return
  m,im,received=self.pending
  if time.monotonic()-received<.12:return
  self.pending=None;st=stamp_to_ns(m.header.stamp);match=match_pose(self.samples,st,.075)
  if match is None:return
  self.saved+=1;name=f'images/frame_{self.saved:03d}.png';im.save(self.out/name);q=match.quaternion;p=match.position
  row={'filename':name,'image_header_timestamp':{'ns':st},'pose_source':'gazebo_ground_truth','original_frame_id':m.header.frame_id,'run_id':self.run_info['run_id'],'pose_match':match.details,'image_time_world_body_pose':{'position_m':dict(zip('xyz',map(float,p))),'quaternion_xyzw':dict(zip('xyzw',map(float,q)))},'world_file_sha256':self.run_info['world']['source_sha256'],'camera_configuration':self.run_info['world']['fixed_camera'],'purpose':'operator-flown target-mapping diagnostic; no target truth'}
  self.log.write(json.dumps(row)+'\n');self.log.flush();self.next=time.monotonic()+2.5
  if self.saved>=12:self.get_logger().info('saved 12 pilot frames');rclpy.shutdown()
 def close(self):self.log.close()
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=ROOT/'target_mapping/runs/pilot_20261115/recorded_views');a=p.parse_args()
 rclpy.init();n=Recorder(a.output)
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.close();n.destroy_node();rclpy.try_shutdown()
