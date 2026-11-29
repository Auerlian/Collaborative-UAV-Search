"""Read-only verification of live MarkerArray and 3D Path outputs."""
import argparse,json,os,time
from pathlib import Path
os.environ['ROS_DOMAIN_ID']='73'
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from visualization_msgs.msg import MarkerArray
from nav_msgs.msg import Path as PathMsg
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,default=Path('target_mapping/evidence/ros_3d_probe.json'));args=ap.parse_args()
rclpy.init();n=Node('mapping_3d_readonly_probe');data={'source':'LIVE ROS topics, SIM_POSE_DEBUG','map':None,'uav':None,'path':None,'targets':None};q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
def mp(m):data['map']={'count':len(m.markers),'frame':m.markers[0].header.frame_id,'namespaces':sorted(set(x.ns for x in m.markers)),'mesh_count':sum(x.type==x.MESH_RESOURCE for x in m.markers)}
def uav(m):
 axes=[x for x in m.markers if x.ns=='camera_optical_axes'];body=[x for x in m.markers if x.ns=='uav_body'];data['uav']={'namespaces':sorted(set(x.ns for x in m.markers)),'body_xyz':[body[0].pose.position.x,body[0].pose.position.y,body[0].pose.position.z] if body else None,'camera_axes':len(axes),'optical_forward':[[p.x,p.y,p.z] for x in axes if x.id==2 for p in x.points]}
def path(m):
 z=[x.pose.position.z for x in m.poses];data['path']={'frame':m.header.frame_id,'points':len(z),'z_min':min(z) if z else None,'z_max':max(z) if z else None}
def tgt(m):data['targets']={'namespaces':sorted(set(x.ns for x in m.markers)),'count':len(m.markers)}
n.create_subscription(MarkerArray,'/target_mapping_3d/simulation_map',mp,q);n.create_subscription(MarkerArray,'/target_mapping_3d/uav',uav,10);n.create_subscription(PathMsg,'/target_mapping_3d/trajectory',path,10);n.create_subscription(MarkerArray,'/target_mapping/markers',tgt,10)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.2)
args.output.write_text(json.dumps(data,indent=2)+'\n');print(json.dumps(data,indent=2));n.destroy_node();rclpy.shutdown()
