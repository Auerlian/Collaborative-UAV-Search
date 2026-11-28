"""Program-simulated native X11 tests of the one-command GUI and ROS observations."""
import hashlib,json,math,re,subprocess,time
from pathlib import Path
from PIL import Image,ImageGrab
import rclpy
from sensor_msgs.msg import Image as RosImage
from rclpy.qos import qos_profile_sensor_data
from keybord_control.common import apply_project_environment
from current_others.tests.gui_native_event_probe import X11Input,Observer,session_for_run,angle_delta
R=Path(__file__).resolve().parents[2];A=R/'current_others/logs/ma52_integration_20261115';A.joinpath('evidence').mkdir(exist_ok=True)
apply_project_environment();rclpy.init();node=Observer();x=X11Input();images={};out={'kind':'program_simulated_native_X11_inputs','steps':{}}
node.create_subscription(RosImage,'/drone_0/image',lambda m:images.update({m.header.stamp.sec*10**9+m.header.stamp.nanosec:hashlib.sha256(bytes(m.data)).hexdigest()}),qos_profile_sensor_data)
def pump(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)
def wait(fn,sec,label):
 end=time.monotonic()+sec
 while time.monotonic()<end:
  pump(.05)
  if fn():return
 raise RuntimeError(f'{label} timeout; status={node.status}, position={node.position}, yaw={node.yaw}')
def snap(label):
 t=subprocess.check_output(['xwininfo','-id',hex(x.window)],text=True)
 g=[int(re.search(p,t).group(1))for p in [r'Absolute upper-left X:\s+(-?\d+)',r'Absolute upper-left Y:\s+(-?\d+)',r'Width:\s+(\d+)',r'Height:\s+(\d+)']];X,Y,W,H=g
 ImageGrab.grab(bbox=(X,Y,X+W,Y+H)).save(A/'evidence'/f'gui_{label}.png')
def save(label):
 pump(.8);before=len(list((session/'images').glob('*.png')));x.tap('space');pump(.5)
 records=[json.loads(line)for line in (session/'metadata.jsonl').read_text().splitlines()];assert len(records)==before+1
 r=records[-1];stamp=r['image_header_timestamp']['ns'];im=Image.open(session/r['filename']);det=r['yolo']['result'];assert stamp==det['image_timestamp_ns'];assert hashlib.sha256(im.tobytes()).hexdigest()==images[stamp];assert r['pose_source']=='gazebo_ground_truth';assert r['world_file_sha256']=='45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e'
 snap(label);value={'filename':r['filename'],'stamp_ns':stamp,'world':r['world'],'detection':det,'pose':r['image_time_world_body_pose'],'raw_matches_ros':True};out['steps'][label]=value;print(label,[round(b['confidence'],3)for b in det.get('detections')or[]],flush=True)
def key_hold(key,seconds):
 before=node.position;yaw=node.yaw;x.key(key,True);pump(seconds);active=node.status;x.key(key,False);pump(.65);out['steps'][key]={'before_position':before,'after_position':node.position,'before_yaw':yaw,'after_yaw':node.yaw,'active_command':active['command_body_frame']}
try:
 wait(lambda:node.status is not None and node.position is not None and node.status['keyboard_active'],10,'ready');session=session_for_run(node.status['run_id'],R/'raw_photo');out['session']=str(session);x.focus();pump(1)
 x.tap('t');wait(lambda:node.status['flight_state']=='FLYING' and node.position[2]>.8,30,'takeoff');out['steps']['takeoff']={'position':node.position,'status':node.status}
 for key in ('w','s','a','d','r','f','q','e'):key_hold(key,.22)
 assert all(abs(out['steps'][k]['active_command'][v])>.001 for k,v in [('w','forward_x_mps'),('s','forward_x_mps'),('a','left_y_mps'),('d','left_y_mps'),('r','up_z_mps'),('f','up_z_mps'),('q','yaw_z_radps'),('e','yaw_z_radps')])
 x.tap('m');wait(lambda:node.status['mouse_yaw_active'],4,'M mouse');pump(.4);out['steps']['mode_mouse']=node.status
 yaw=node.yaw;x.warp(480,300);x.button(3,True)
 for px in (450,420,390,360,330,300,270,240):x.warp(px,300);pump(.07)
 x.button(3,False);pump(.6);out['steps']['mouse_yaw_delta']=angle_delta(node.yaw,yaw);assert abs(out['steps']['mouse_yaw_delta'])>.02
 x.tap('m');wait(lambda:not node.status['mouse_yaw_active'],4,'M keyboard');pump(.4);assert abs(node.status['command_body_frame']['yaw_z_radps'])<.001;out['steps']['mode_keyboard']=node.status
 # Orient towards the seated human on the armchair, within the validated vertical shaft.
 if angle_delta(-.65,node.yaw)<0:key='e'
 else:key='q'
 x.key(key,True);wait(lambda:abs(angle_delta(-.65,node.yaw))<.035,15,'look at person');x.key(key,False);pump(.8);save('target_view')
 # Turn in place to a blank wall; no unsafe translation through furniture.
 if angle_delta(1.6,node.yaw)>0:key='q'
 else:key='e'
 x.key(key,True);wait(lambda:abs(angle_delta(1.6,node.yaw))<.035,20,'negative yaw');x.key(key,False);pump(.8);save('other_view')
 x.tap('l');wait(lambda:node.status['flight_state']=='STOPPED' and not node.status['motors_enabled'],30,'land');out['steps']['landing']={'position':node.position,'status':node.status};out['passed']=True
except Exception as exc:
 out.update(passed=False,error=repr(exc));print('ERROR',repr(exc),flush=True)
 try:
  x.release_physical_inputs();x.focus();pump(.3);x.tap('l');wait(lambda:node.status['flight_state']=='STOPPED' and not node.status['motors_enabled'],30,'recovery land');out['recovery_landing']=node.status
 except Exception as e:out['recovery_error']=repr(e)
finally:
 x.release_physical_inputs();x.close();node.destroy_node();rclpy.try_shutdown();(A/'live_flight.json').write_text(json.dumps(out,ensure_ascii=False,indent=2))
if not out.get('passed'):raise SystemExit(1)
