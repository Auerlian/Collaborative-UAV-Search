"""Exercise manager landing after closing the GUI while airborne, using X11 input."""
import ctypes,hashlib,json,math,re,subprocess,time
from pathlib import Path
from PIL import Image,ImageGrab
import rclpy
from sensor_msgs.msg import Image as RosImage
from rclpy.qos import qos_profile_sensor_data
from keybord_control.common import apply_project_environment
from current_others.tests.gui_native_event_probe import X11Input,XClientMessage,Observer,session_for_run,angle_delta
R=Path(__file__).resolve().parents[2];A=R/'current_others/logs/ma52_integration_20261115';apply_project_environment();rclpy.init();n=Observer();x=X11Input();observed={};result={'kind':'program_simulated_X11_close_and_inputs'}
n.create_subscription(RosImage,'/drone_0/image',lambda m:observed.update({m.header.stamp.sec*10**9+m.header.stamp.nanosec:hashlib.sha256(bytes(m.data)).hexdigest()}),qos_profile_sensor_data)
def pump(t):
 end=time.monotonic()+t
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
def wait(fn,t,label):
 end=time.monotonic()+t
 while time.monotonic()<end:
  pump(.06)
  if fn():return
 raise RuntimeError(f'{label}: {n.status}')
try:
 wait(lambda:n.status is not None and n.position is not None,8,'status');session=session_for_run(n.status['run_id'],R/'raw_photo');x.focus();pump(1)
 x.tap('t');wait(lambda:n.status['flight_state']=='FLYING' and n.position[2]>.8,30,'takeoff');result['airborne']=n.status
 delta=angle_delta(0,n.yaw);key='q' if delta>0 else 'e';x.key(key,True);wait(lambda:abs(angle_delta(0,n.yaw))<.035,20,'yaw');x.key(key,False);pump(1)
 before=len(list((session/'images').glob('*.png')));x.tap('space');pump(.5);records=[json.loads(l)for l in (session/'metadata.jsonl').read_text().splitlines()];assert len(records)==before+1
 rec=records[-1];stamp=rec['image_header_timestamp']['ns'];assert hashlib.sha256(Image.open(session/rec['filename']).tobytes()).hexdigest()==observed[stamp];assert rec['yolo']['result']['image_timestamp_ns']==stamp
 result['empty_candidate']={'file':str(session/rec['filename']),'detection':rec['yolo']['result'],'raw_matches_ros':True}
 t=subprocess.check_output(['xwininfo','-id',hex(x.window)],text=True);g=[int(re.search(p,t).group(1))for p in [r'Absolute upper-left X:\s+(-?\d+)',r'Absolute upper-left Y:\s+(-?\d+)',r'Width:\s+(\d+)',r'Height:\s+(\d+)']];X,Y,W,H=g;ImageGrab.grab(bbox=(X,Y,X+W,Y+H)).save(A/'evidence/gui_empty_candidate.png')
 # Ask the window manager to close the real GUI. Do not send the land action ourselves.
 event=XClientMessage();event.type=33;event.display=x.display;event.window=x.window;event.message_type=x.x11.XInternAtom(x.display,b'WM_PROTOCOLS',0);event.format=32;event.data.longs[0]=x.x11.XInternAtom(x.display,b'WM_DELETE_WINDOW',0);event.data.longs[1]=0
 x.x11.XSendEvent(x.display,x.window,0,0,ctypes.byref(event));x.x11.XFlush(x.display);result['window_close_sent']=True
 wait(lambda:n.status and n.status['flight_state']=='STOPPED' and not n.status['motors_enabled'],35,'manager landing');result['landing']=n.status;result['passed']=True
except Exception as e:
 result.update(passed=False,error=repr(e));print('ERROR',repr(e),flush=True)
finally:
 x.release_physical_inputs();x.close();n.destroy_node();rclpy.try_shutdown();(A/'airborne_close.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
if not result.get('passed'):raise SystemExit(1)
print('airborne close landed',result['landing']['world_position_m'],flush=True)
