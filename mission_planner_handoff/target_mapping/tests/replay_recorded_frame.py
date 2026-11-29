"""Replay one pre-existing UAV exposure and its actual bracket poses on domain 74 only."""
import json,time,os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
os.environ['ROS_DOMAIN_ID']='74'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from PIL import Image as PILImage
from keybord_control.capture_gui import STATUS_QOS
ROOT=Path(__file__).resolve().parents[2];session=ROOT/'raw_photo/session_20261115T171830_288661Z_d0dea943'
meta=[json.loads(x) for x in (session/'metadata.jsonl').read_text().splitlines()][1]
posefile=ROOT/'current_others/logs/runs/run_20261115T171815_352731Z_9146100e/drone_0/pose.jsonl'
stamps={meta['pose_match']['before_stamp_ns'],meta['pose_match']['after_stamp_ns']}
poses=sorted((json.loads(x) for x in posefile.read_text().splitlines() if json.loads(x)['stamp_ns'] in stamps),key=lambda x:x['stamp_ns'])
assert len(poses)==2
rclpy.init();n=Node('isolated_recorded_uav_replay');op=n.create_publisher(Odometry,'/evaluation/drone_0/ground_truth',qos_profile_sensor_data);ip=n.create_publisher(Image,'/drone_0/image',qos_profile_sensor_data);cp=n.create_publisher(CameraInfo,'/drone_0/camera_info',qos_profile_sensor_data);rp=n.create_publisher(String,'/manual_control/drone_0/run_info',STATUS_QOS)
time.sleep(2)
run=String();run.data=(posefile.parent/'run_info.json').read_text();rp.publish(run);time.sleep(.5)
for p in poses:
 msg=Odometry();msg.header.frame_id=p['frame_id'];msg.child_frame_id=p['child_frame_id'];msg.header.stamp.sec=p['stamp_ns']//10**9;msg.header.stamp.nanosec=p['stamp_ns']%10**9
 for key,val in p['world_body_pose']['position_m'].items():setattr(msg.pose.pose.position,key,val)
 for key,val in p['world_body_pose']['quaternion_xyzw'].items():setattr(msg.pose.pose.orientation,key,val)
 op.publish(msg);time.sleep(.15)
c=CameraInfo();c.header.frame_id=meta['original_frame_id'];c.width=640;c.height=480;c.k=[467.7427291870117,0.,320.,0.,467.74269104003906,240.,0.,0.,1.];c.d=[0.]*5
im=PILImage.open(session/meta['filename']).convert('RGB');m=Image();m.header.frame_id=meta['original_frame_id'];ns=meta['image_header_timestamp']['ns'];m.header.stamp.sec=ns//10**9;m.header.stamp.nanosec=ns%10**9;m.width=640;m.height=480;m.step=1920;m.encoding='rgb8';m.data=im.tobytes()
for i in range(25):cp.publish(c);ip.publish(m);time.sleep(.25)
n.destroy_node();rclpy.shutdown();print('Published recorded frame and original two bracket odometry samples on isolated domain 74')
