#!/usr/bin/env python3
"""Render Gazebo-debug UAV, optical axes and 3D history. Never publishes control."""
import argparse,json,os,sys,time
from pathlib import Path
import numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment,stamp_to_ns
apply_project_environment()
if 'TARGET_MAPPING_ROS_DOMAIN_ID' in os.environ:os.environ['ROS_DOMAIN_ID']=os.environ['TARGET_MAPPING_ROS_DOMAIN_ID']
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Point,PoseStamped
from nav_msgs.msg import Odometry,Path as PathMsg
from visualization_msgs.msg import Marker,MarkerArray
from std_msgs.msg import String
from keybord_control.capture_gui import STATUS_QOS
from target_mapping.geometry import camera_pose

def accepted_camera(info,world_sha256,generated=False):
 """Camera mount (offset xyz, rpy) of a run this view may draw, or None.

 MA52 runs must use the pinned MA52 world and its level camera. Generated-world runs (the Room Search card
 when MA52 is not provisioned) carry their own world and a pitched camera, so the mount is taken from the
 run: this node used to be skipped for them and RViz never showed the drone (ThinkBook, 2026-11-23)."""
 try:
  world=info['world'];camera=world['fixed_camera'];pose=[float(v) for v in camera['pose_xyz_rpy']]
  if info['pose_source']!='gazebo_ground_truth' or len(pose)!=6:return None
  if generated:
   return (pose[:3],pose[3:]) if world.get('selection')=='generated' and world.get('source_sha256') else None
  return (pose[:3],pose[3:]) if world['source_sha256']==world_sha256 and np.allclose(pose,[.2,0,-.02,0,0,0]) else None
 except (KeyError,ValueError,TypeError):return None

def point(a):
 p=Point();p.x,p.y,p.z=map(float,a);return p
class Uav3D(Node):
 def __init__(self,c,generated=False):
  super().__init__('uav_3d_visualizer');self.c=c;self.generated=generated;self.mount=None;self.run=None;self.samples=[];self.last=None;self.recv=0.;self.path=PathMsg();self.path.header.frame_id=c['frame_id']
  self.pub=self.create_publisher(MarkerArray,c['uav_topic'],10);self.pathpub=self.create_publisher(PathMsg,c['trajectory_topic'],10)
  self.create_subscription(String,'/manual_control/drone_0/run_info',self.runinfo,STATUS_QOS);self.create_subscription(Odometry,'/evaluation/drone_0/ground_truth',self.odom,qos_profile_sensor_data);self.create_timer(.1,self.publish)
 def runinfo(self,m):
  try:
   d=json.loads(m.data);self.mount=accepted_camera(d,self.c['world_sha256'],self.generated)
   if self.mount is None:raise ValueError('run mismatch')
   if self.run and self.run!=d['run_id']:self.path.poses.clear();self.last=None
   self.run=d['run_id']
  except (KeyError,ValueError,TypeError):self.run=None;self.path.poses.clear();self.last=None
 def odom(self,m):
  if not self.run or m.header.frame_id!='map' or m.child_frame_id!='drone_0':return
  p=m.pose.pose.position;q=m.pose.pose.orientation;pos=np.array([p.x,p.y,p.z]);quat=np.array([q.x,q.y,q.z,q.w]);stamp=stamp_to_ns(m.header.stamp)
  if stamp<=0 or not np.all(np.isfinite(pos)) or not .9<np.linalg.norm(quat)<1.1:return
  if self.last and (stamp<self.last[0]-100_000_000 or np.linalg.norm(pos-self.last[1])>1.0):self.path.poses.clear()
  self.last=(stamp,pos,quat);self.recv=time.monotonic()
  if not self.path.poses or np.linalg.norm(pos-np.array([self.path.poses[-1].pose.position.x,self.path.poses[-1].pose.position.y,self.path.poses[-1].pose.position.z]))>.04:
   ps=PoseStamped();ps.header.frame_id=self.c['frame_id'];ps.header.stamp=m.header.stamp;ps.pose=m.pose.pose;self.path.poses.append(ps);self.path.poses=self.path.poses[-2500:]
 def m(self,typ,ns,id,xyz):
  m=Marker();m.header.frame_id=self.c['frame_id'];m.header.stamp=self.get_clock().now().to_msg();m.type=typ;m.ns=ns;m.id=id;m.action=Marker.ADD;m.pose.position=point(xyz);m.pose.orientation.w=1.;m.color.a=1.;m.lifetime.sec=2;return m
 def publish(self):
  if not self.last:return
  arr=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;arr.markers.append(clear);_,pos,q=self.last
  if time.monotonic()-self.recv < self.c['max_pose_age_s']:
   body=self.m(Marker.CUBE,'uav_body',0,pos);body.pose.orientation.x,body.pose.orientation.y,body.pose.orientation.z,body.pose.orientation.w=map(float,q);body.scale.x=.47;body.scale.y=.47;body.scale.z=.11;body.color.r=.1;body.color.g=.55;body.color.b=1.;arr.markers.append(body)
   cam,rot=camera_pose(pos,q,*self.mount);s=self.m(Marker.SPHERE,'camera_origin',0,cam);s.scale.x=s.scale.y=s.scale.z=.09;s.color.r=1.;s.color.g=.8;arr.markers.append(s)
   # optical x right red, y down green, z forward blue
   for i,col in enumerate(((1.,0.,0.),(0.,1.,0.),(0.3,.7,1.))):
    m=self.m(Marker.ARROW,'camera_optical_axes',i,[0,0,0]);m.points=[point(cam),point(cam+rot[:,i]*(.85 if i==2 else .35))];m.scale.x=.025;m.scale.y=.055;m.scale.z=.06;m.color.r,m.color.g,m.color.b=col;arr.markers.append(m)
   label=self.m(Marker.TEXT_VIEW_FACING,'uav_debug_label',0,pos+np.array([0,0,.3]));label.text=f'SIM_POSE_DEBUG UAV ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) m\noptical +Z: blue';label.scale.z=.19;label.color.r=.8;label.color.g=1.;label.color.b=1.;arr.markers.append(label)
  self.pub.publish(arr);self.path.header.stamp=self.get_clock().now().to_msg();self.pathpub.publish(self.path)
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,default=ROOT/'target_mapping/config/3d_map_config.yaml');ap.add_argument('--generated',action='store_true',help='draw a generated-world run (frame map, camera mount from the run)');a=ap.parse_args();c=yaml.safe_load(a.config.read_text())
 if a.generated:c['frame_id']='map'
 rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Uav3D(c,a.generated)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  if rclpy.ok():
   clear=Marker();clear.action=Marker.DELETEALL;arr=MarkerArray();arr.markers.append(clear);node.pub.publish(arr);empty=PathMsg();empty.header.frame_id=c['frame_id'];empty.header.stamp=node.get_clock().now().to_msg();node.pathpub.publish(empty)
  node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
