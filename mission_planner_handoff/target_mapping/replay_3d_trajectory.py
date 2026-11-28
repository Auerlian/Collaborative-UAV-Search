#!/usr/bin/env python3
"""Show an explicitly labelled previously recorded Gazebo UAV flight, with real z."""
import argparse,json,os,sys,copy
from pathlib import Path
import numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment
apply_project_environment()
if 'TARGET_MAPPING_ROS_DOMAIN_ID' in os.environ:os.environ['ROS_DOMAIN_ID']=os.environ['TARGET_MAPPING_ROS_DOMAIN_ID']
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from nav_msgs.msg import Path as PathMsg
from geometry_msgs.msg import PoseStamped,Point,Pose
from visualization_msgs.msg import Marker,MarkerArray
from target_mapping.geometry import camera_pose
class Replay(Node):
 def __init__(self,c,pose_log,stats,frame_metadata=None,frame_stamp=None):
  super().__init__('recorded_sim_debug_trajectory');info=json.loads((pose_log.parent/'run_info.json').read_text());world=info['world']
  if world['source_sha256']!=c['world_sha256'] or info['pose_source']!='gazebo_ground_truth':raise ValueError('recording scene/pose not verified')
  self.path=PathMsg();self.path.header.frame_id=c['frame_id'];self.p=c['frame_id'];last=None;raw=0
  for l in pose_log.open():
   d=json.loads(l);body=d.get('world_body_pose')
   if body is None:continue
   p=body['position_m'];q=body['quaternion_xyzw'];v=np.array([p[k] for k in 'xyz']);raw+=1
   if not np.all(np.isfinite(v)) or (last is not None and np.linalg.norm(v-last)<.05):continue
   ps=PoseStamped();ps.header.frame_id=self.p;ps.header.stamp.sec=int(d['stamp_ns']//10**9);ps.header.stamp.nanosec=int(d['stamp_ns']%10**9)
   ps.pose.position.x,ps.pose.position.y,ps.pose.position.z=map(float,v);ps.pose.orientation.x,ps.pose.orientation.y,ps.pose.orientation.z,ps.pose.orientation.w=[float(q[k]) for k in 'xyzw'];self.path.poses.append(ps);last=v
  if not self.path.poses:raise ValueError('no valid recorded poses')
  self.marker=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;self.marker.markers.append(clear);lastpose=self.path.poses[-1].pose
  if frame_metadata is not None:
   records=[json.loads(line) for line in frame_metadata.read_text().splitlines() if json.loads(line)['image_header_timestamp']['ns']==frame_stamp]
   if len(records)!=1 or records[0]['run_id']!=info['run_id'] or records[0]['world_file_sha256']!=world['source_sha256']:raise ValueError('frame metadata does not match recorded run')
   b=records[0]['image_time_world_body_pose'];lastpose=Pose();lastpose.position.x,lastpose.position.y,lastpose.position.z=[float(b['position_m'][k]) for k in 'xyz'];lastpose.orientation.x,lastpose.orientation.y,lastpose.orientation.z,lastpose.orientation.w=[float(b['quaternion_xyzw'][k]) for k in 'xyzw']
  m=Marker();m.header.frame_id=self.p;m.ns='RECORDED_SIM_POSE_DEBUG_LABEL';m.id=0;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;m.pose=copy.deepcopy(lastpose);m.pose.position.z+=.7;m.scale.z=.25;m.color.r=1.;m.color.g=.8;m.color.a=1.;m.text='RECORDED trajectory | SIM_POSE_DEBUG | not live';self.marker.markers.append(m)
  body=Marker();body.header.frame_id=self.p;body.ns='RECORDED_UAV';body.id=0;body.type=Marker.CUBE;body.action=Marker.ADD;body.pose=copy.deepcopy(lastpose);body.scale.x=.47;body.scale.y=.47;body.scale.z=.11;body.color.r=.1;body.color.g=.55;body.color.b=1.;body.color.a=1.;self.marker.markers.append(body)
  p=lastpose.position;q=lastpose.orientation;origin,rotation=camera_pose([p.x,p.y,p.z],[q.x,q.y,q.z,q.w]);arrow=Marker();arrow.header.frame_id=self.p;arrow.ns='RECORDED_OPTICAL_FORWARD';arrow.type=Marker.ARROW;arrow.action=Marker.ADD;arrow.pose.orientation.w=1.;arrow.scale.x=.025;arrow.scale.y=.055;arrow.scale.z=.06;arrow.color.r=.3;arrow.color.g=.7;arrow.color.b=1.;arrow.color.a=1.
  for v in (origin,origin+rotation[:,2]*.85):
   pt=Point();pt.x,pt.y,pt.z=map(float,v);arrow.points.append(pt)
  self.marker.markers.append(arrow)
  self.pub=self.create_publisher(PathMsg,c['trajectory_topic'],10);self.markpub=self.create_publisher(MarkerArray,c['uav_topic'],10);self.timer=self.create_timer(.2,self.publish)
  z=[x.pose.position.z for x in self.path.poses];result={'source':'previous operator flight, recorded Gazebo pose (no target truth)','run_id':info['run_id'],'world_sha256':world['source_sha256'],'raw_pose_samples':raw,'displayed_points':len(z),'min_z_m':min(z),'max_z_m':max(z),'frame':self.p,'live':False,'uav_marker_image_stamp_ns':frame_stamp if frame_metadata is not None else None};stats.write_text(json.dumps(result,indent=2)+'\n');self.get_logger().info(json.dumps(result))
 def publish(self):
  now=self.get_clock().now().to_msg();self.path.header.stamp=now
  for m in self.marker.markers:m.header.stamp=now;m.lifetime.sec=2
  self.pub.publish(self.path);self.markpub.publish(self.marker)
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--pose-log',type=Path,required=True);ap.add_argument('--stats',type=Path,default=ROOT/'target_mapping/evidence/replay_3d_stats.json');ap.add_argument('--frame-metadata',type=Path);ap.add_argument('--frame-stamp-ns',type=int);a=ap.parse_args()
 if (a.frame_metadata is None)!=(a.frame_stamp_ns is None):ap.error('frame metadata and stamp must be supplied together')
 c=yaml.safe_load((ROOT/'target_mapping/config/3d_map_config.yaml').read_text());rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Replay(c,a.pose_log,a.stats,a.frame_metadata,a.frame_stamp_ns)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:
  if rclpy.ok():
   clear=Marker();clear.action=Marker.DELETEALL;arr=MarkerArray();arr.markers.append(clear);node.markpub.publish(arr);empty=PathMsg();empty.header.frame_id=c['frame_id'];empty.header.stamp=node.get_clock().now().to_msg();node.pub.publish(empty)
  node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
