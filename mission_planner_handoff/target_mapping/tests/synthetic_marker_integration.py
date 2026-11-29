"""ROS integration on isolated domain: all inputs are SYNTHETIC, never target truth."""
import argparse,copy,json,os,signal,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT));os.environ['ROS_DOMAIN_ID']='75';os.environ['TARGET_MAPPING_ROS_DOMAIN_ID']='75'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry,Path as RosPath
from visualization_msgs.msg import MarkerArray,Marker
from PIL import Image
import numpy as np
from keybord_control.capture_gui import STATUS_QOS
from target_mapping.geometry import camera_pose,project
ap=argparse.ArgumentParser();ap.add_argument('--work',type=Path,required=True);ap.add_argument('--hold-seconds',type=float,default=0.);args=ap.parse_args();work=args.work.resolve();work.mkdir(parents=True,exist_ok=False);inputs=work/'synthetic_inputs';inputs.mkdir();meta=inputs/'metadata.jsonl';records=[];views=[];K=np.array(json.loads((ROOT/'target_mapping/input_contract.json').read_text())['camera']['K']).reshape(3,3);sha='45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e'
for i,y in enumerate([0.,.5]):
 im=inputs/f'synthetic_{i}.png';Image.new('RGB',(640,480)).save(im);c,r=camera_pose([0,y,1],[0,0,0,1]);st=1_000_000_000+i*100_000_000
 views.append({'image_path':str(im),'metadata_jsonl':str(meta),'pixel_xy':project([4,.2,.8],c,r,K).tolist()})
 records.append({'filename':im.name,'image_header_timestamp':{'ns':st},'pose_source':'gazebo_ground_truth','original_frame_id':'drone_0/camera_optical_frame','run_id':'SYNTHETIC_TEST_ONLY','world_file_sha256':sha,'camera_configuration':{'pose_xyz_rpy':[.2,0,-.02,0,0,0],'width':640,'height':480,'horizontal_fov_rad':1.2},'pose_match':{'method':'exact_timestamp','time_error_seconds':0},'image_time_world_body_pose':{'position_m':dict(zip('xyz',[0,y,1])),'quaternion_xyzw':dict(zip('xyzw',[0,0,0,1]))}})
meta.write_text(''.join(json.dumps(x)+'\n' for x in records));selection=inputs/'synthetic_selection.json';selection.write_text(json.dumps({'pose_source':'SIM_POSE_DEBUG','track_id':'7','observations':views}));out=work/'node_run';cfg=json.loads((ROOT/'target_mapping/config.json').read_text());cfg['localized_target_timeout_s']=3.;config=work/'test_config.json';config.write_text(json.dumps(cfg));log=(work/'node.log').open('w');proc=subprocess.Popen([str(ROOT/'.venv-yolo/bin/python'),'-m','target_mapping.node','--config',str(config),'--mode','SIM_POSE_DEBUG','--run-dir',str(out)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy())
rclpy.init();n=Node('synthetic_marker_test');active={};events=[];messages=[];paths=[]
def callback(msg):
 messages.append(msg)
 for x in msg.markers:
  if x.ns!='detected_humans':continue
  events.append((x.id,x.action))
  if x.action==Marker.DELETE:active.pop(x.id,None)
  elif x.action==Marker.ADD:active[x.id]=x
n.create_subscription(MarkerArray,'/target_mapping/detected_humans',callback,10);n.create_subscription(RosPath,'/target_mapping/path',lambda msg:paths.append(msg),10);pub=n.create_publisher(String,'/manual_control/drone_0/run_info',STATUS_QOS);odom=n.create_publisher(Odometry,'/evaluation/drone_0/ground_truth',qos_profile_sensor_data)
def spin_until(predicate,timeout=8):
 deadline=time.monotonic()+timeout
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.1)
  if predicate():return
 raise AssertionError(f'timed out; active={list(active)}, events={events[-10:]}')
def write_json(path,value):
 tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value));os.replace(tmp,path)
try:
 time.sleep(1);m=String();m.data=json.dumps({'run_id':'SYNTHETIC_TEST_ONLY','pose_source':'gazebo_ground_truth','world':{'source_sha256':sha,'fixed_camera':{'pose_xyz_rpy':[.2,0,-.02,0,0,0]}}});pub.publish(m)
 result=subprocess.run([str(ROOT/'.venv-yolo/bin/python'),str(ROOT/'target_mapping/manual_correspondence.py'),str(selection),'--output',str(out/'manual_results/synthetic.json')],cwd=ROOT,capture_output=True,text=True,timeout=10)
 if result.returncode:raise RuntimeError(result.stderr)
 target=out/'manual_results/synthetic.json';value=json.loads(target.read_text());spin_until(lambda:7 in active);first=copy.deepcopy(active[7]);assert first.type==Marker.SPHERE and first.action==Marker.ADD and first.header.frame_id=='gazebo_world_debug'
 assert [first.scale.x,first.scale.y,first.scale.z]==[.2,.2,.2] and [first.color.r,first.color.g,first.color.b,first.color.a]==[1.,0.,0.,1.]
 assert np.allclose([first.pose.position.x,first.pose.position.y,first.pose.position.z],[4,.2,.8]);assert value['position_semantics']=='visible_surface_proxy'
 # Move the synthetic UAV while retaining an identical world-space target.
 for x in (0.,.3):
  o=Odometry();o.header.frame_id='map';o.child_frame_id='drone_0';o.header.stamp.sec=1;o.header.stamp.nanosec=int(x*100_000_000);o.pose.pose.position.x=float(x);o.pose.pose.orientation.w=1.;odom.publish(o);time.sleep(.15)
 spin_until(lambda:paths and paths[-1].poses and abs(paths[-1].poses[-1].pose.position.x-.3)<1e-6)
 before=len(messages);spin_until(lambda:len(messages)>before and 7 in active);assert np.allclose([active[7].pose.position.x,active[7].pose.position.y,active[7].pose.position.z],[4,.2,.8])
 # A second target gets a distinct stable ID; it cannot overwrite target 7.
 other=copy.deepcopy(value);other['track_id']='person-B';other['point_xyz_m']=[3.8,.3,.2];other_path=out/'manual_results/other.json';write_json(other_path,other);spin_until(lambda:len(active)==2);other_id=next(k for k in active if k!=7);assert other_id!=7
 other_path.unlink();spin_until(lambda:other_id not in active);assert 7 in active
 # A newer estimate for the same ID replaces its position without a duplicate.
 value['point_xyz_m']=[4.1,.2,1.4];newer=out/'manual_results/newer.json';write_json(newer,value);spin_until(lambda:7 in active and abs(active[7].pose.position.z-1.4)<1e-6);assert len(active)==1
 # Removing that estimate must not resurrect its older, less recent file.
 newer.unlink();spin_until(lambda:7 not in active);write_json(target,value);spin_until(lambda:7 in active and abs(active[7].pose.position.z-1.4)<1e-6)
 # Direction-only / lost targets must immediately delete the old red sphere.
 value['state']='BEARING_ONLY';write_json(target,value);spin_until(lambda:7 not in active);assert (7,Marker.DELETE) in events
 # Reappearance reuses ID; expiry deletes it without an update.
 value['state']='TENTATIVE';write_json(target,value);spin_until(lambda:7 in active);spin_until(lambda:7 not in active,timeout=6)
 assert not any(sum(x.action==Marker.ADD and x.ns=='detected_humans' and x.id==7 for x in m.markers)>1 for m in messages)
 assert 'MANUAL_CORRESPONDENCE' in (out/'target_observations.csv').read_text()
 summary={'status':'PASS','synthetic_only':True,'topic':'/target_mapping/detected_humans','frame':'gazebo_world_debug','track_id':7,'diameter_m':.2,'color_rgba':[1,0,0,1],'initial_xyz_m':[4,.2,.8],'updated_xyz_m':[4.1,.2,1.4],'position_semantics':'visible_surface_proxy','same_id_updated':True,'distinct_tracks_have_distinct_ids':True,'older_estimate_does_not_reappear':True,'synthetic_uav_motion_preserved_world_position':True,'bearing_only_deletes':True,'expiry_deletes':True,'duplicate_marker_in_one_update':False,'note':'Synthetic inputs; no real human localization claim'};(work/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary))
 if args.hold_seconds>0:
  # A separate display-only notice makes it impossible to mistake the red
  # sphere in a screenshot for a real detected person.
  notice=n.create_publisher(MarkerArray,'/target_mapping/synthetic_test_notice',10);banner=Marker();banner.header.frame_id='gazebo_world_debug';banner.ns='SYNTHETIC_TEST_NOTICE';banner.type=Marker.TEXT_VIEW_FACING;banner.action=Marker.ADD;banner.pose.position.x=4.;banner.pose.position.y=.2;banner.pose.position.z=2.;banner.pose.orientation.w=1.;banner.scale.z=.28;banner.color.r=1.;banner.color.g=1.;banner.color.a=1.;banner.text='SYNTHETIC TEST ONLY - NOT A REAL HUMAN';banner.lifetime.sec=2;arr=MarkerArray();arr.markers.append(banner)
  value['point_xyz_m']=[4.,.2,.8];write_json(target,value);spin_until(lambda:7 in active);(work/'screenshot_ready').write_text('SYNTHETIC ONLY\n')
  end=time.monotonic()+args.hold_seconds;refresh=0.
  while time.monotonic()<end:
   now=time.monotonic()
   if now>=refresh:write_json(target,value);notice.publish(arr);refresh=now+.5
   rclpy.spin_once(n,timeout_sec=.1)
finally:
 n.destroy_node();rclpy.shutdown();proc.send_signal(signal.SIGINT)
 try:proc.wait(timeout=8)
 except subprocess.TimeoutExpired:proc.kill();proc.wait()
 log.close()
