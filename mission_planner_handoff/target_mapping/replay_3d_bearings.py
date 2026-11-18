#!/usr/bin/env python3
"""Render recorded YOLO bearing observations as explicitly labelled rays only."""
import argparse,csv,json,os,sys
from pathlib import Path
import numpy as np,yaml
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from keybord_control.common import apply_project_environment
apply_project_environment()
if 'TARGET_MAPPING_ROS_DOMAIN_ID' in os.environ:os.environ['ROS_DOMAIN_ID']=os.environ['TARGET_MAPPING_ROS_DOMAIN_ID']
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray
def recorded_markers(frame,rows):
  array=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;array.markers.append(clear)
  for i,row in enumerate(rows):
   origin=np.array(json.loads(row['camera_xyz_m']),float);direction=np.array(json.loads(row['ray_world_unit']),float)
   if not np.isfinite(origin).all() or abs(np.linalg.norm(direction)-1)>.001:raise ValueError('invalid recorded ray')
   end=origin+1.5*direction;m=Marker();m.header.frame_id=frame;m.ns='RECORDED_BEARING_ONLY';m.id=i;m.type=Marker.LINE_LIST;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.035;m.color.r=1.;m.color.g=.48;m.color.a=1.
   for v in (origin,end):
    p=Point();p.x,p.y,p.z=map(float,v);m.points.append(p)
   array.markers.append(m)
   label=Marker();label.header.frame_id=frame;label.ns='RECORDED_BEARING_LABEL';label.id=i;label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose.position.x,label.pose.position.y,label.pose.position.z=map(float,end);label.pose.position.z+=.15*i;label.pose.orientation.w=1.;label.scale.z=.15;label.color.r=1.;label.color.g=.9;label.color.a=1.;label.text=f"REPLAY #{row['track_id']} BEARING ONLY | NO DEPTH";array.markers.append(label)
  return array

class ReplayBearings(Node):
 def __init__(self,c,records,stamp,run_info,capture_metadata):
  super().__init__('recorded_debug_bearings');info=json.loads(run_info.read_text())
  if info['pose_source']!='gazebo_ground_truth' or info['world']['source_sha256']!=c['world_sha256']:raise ValueError('recorded run mismatch')
  matches=[json.loads(line) for line in capture_metadata.read_text().splitlines() if json.loads(line)['image_header_timestamp']['ns']==stamp]
  if len(matches)!=1 or matches[0]['run_id']!=info['run_id'] or matches[0]['world_file_sha256']!=c['world_sha256']:raise ValueError('image recording and run info do not match')
  with records.open() as f:rows=[r for r in csv.DictReader(f) if r['image_stamp_ns']==str(stamp) and r['state']=='BEARING_ONLY' and r['pose_source']=='SIM_POSE_DEBUG']
  if not rows:raise ValueError('no actual bearing-only records for that timestamp')
  self.frame=c['frame_id'];self.array=recorded_markers(self.frame,rows)
  self.pub=self.create_publisher(MarkerArray,'/target_mapping/markers',10);self.timer=self.create_timer(.2,self.publish);self.get_logger().info(f'RECORDED ONLY: {len(rows)} bearing rays, image stamp {stamp}, no target coordinates')
 def publish(self):
  now=self.get_clock().now().to_msg()
  for m in self.array.markers:m.header.stamp=now;m.lifetime.sec=2
  self.pub.publish(self.array)
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--observations',type=Path,required=True);ap.add_argument('--run-info',type=Path,required=True);ap.add_argument('--capture-metadata',type=Path,required=True);ap.add_argument('--stamp-ns',type=int,required=True);a=ap.parse_args();c=yaml.safe_load((ROOT/'target_mapping/config/3d_map_config.yaml').read_text());rclpy.init(signal_handler_options=SignalHandlerOptions.NO);n=ReplayBearings(c,a.observations,a.stamp_ns,a.run_info,a.capture_metadata)
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:
  if rclpy.ok():
   clear=Marker();clear.action=Marker.DELETEALL;arr=MarkerArray();arr.markers.append(clear);n.pub.publish(arr)
  n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
