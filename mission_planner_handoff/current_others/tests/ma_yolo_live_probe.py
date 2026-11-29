"""Native X11 inputs against the real capture GUI; never publishes flight commands."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import time

from PIL import Image as PILImage, ImageGrab
import rclpy
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data

from current_others.tests.gui_native_event_probe import X11Input, Observer, session_for_run, angle_delta
from keybord_control.common import apply_project_environment

ROOT = Path(__file__).resolve().parents[2]
AUDIT = ROOT / "current_others/logs/ma_yolo_integration_20261115"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=["initial", "view", "land", "focus"])
    parser.add_argument("--label", default="view")
    parser.add_argument("--yaw", type=float)
    parser.add_argument("--height", type=float)
    parser.add_argument("--forward", type=float, default=0)
    args = parser.parse_args()
    apply_project_environment(); rclpy.init()
    node = Observer(); x = X11Input(); observed = {}
    node.create_subscription(Image, "/drone_0/image", lambda m: observed.update({
        int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec):hashlib.sha256(bytes(m.data)).hexdigest()
    }), qos_profile_sensor_data)
    result = {"stage": args.stage, "label": args.label, "test_kind": "program_simulated_native_X11_inputs"}

    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)

    def wait(predicate, seconds, label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            pump(.05)
            if predicate():return
        raise RuntimeError(f"timeout: {label}; status={node.status}, position={node.position}")

    def capture(label):
        pump(.65)
        before=len(list((session/'images').glob('*.png')))
        x.tap('space');pump(.45)
        records=[json.loads(line) for line in (session/'metadata.jsonl').read_text().splitlines()]
        assert len(records)==before+1, 'Space did not save a unique image'
        record=records[-1]; stamp=record['image_header_timestamp']['ns']; im=PILImage.open(session/record['filename'])
        assert hashlib.sha256(im.tobytes()).hexdigest()==observed[stamp], 'Saved PNG differs from received raw ROS RGB'
        assert record['pose_source']=='gazebo_ground_truth'
        detection=record.get('yolo',{}).get('result',{})
        assert detection.get('image_timestamp_ns')==stamp
        for box in detection.get('detections') or []:
            assert box['image_timestamp_ns']==stamp and 0<=box['x1']<box['x2']<=640 and 0<=box['y1']<box['y2']<=480
        out={'label':label,'session':str(session),'image':record['filename'],'timestamp_ns':stamp,
             'detection':detection,'position':node.position,'yaw':node.yaw,'pose_match':record['pose_match'],
             'raw_rgb_matches_ros':True}
        text=subprocess.check_output(['xwininfo','-id',hex(x.window)],text=True)
        geom=[int(re.search(pattern,text).group(1)) for pattern in [r'Absolute upper-left X:\s+(-?\d+)',r'Absolute upper-left Y:\s+(-?\d+)',r'Width:\s+(\d+)',r'Height:\s+(\d+)']]
        X,Y,W,H=geom;ImageGrab.grab(bbox=(X,Y,X+W,Y+H)).save(AUDIT/'evidence'/f'gui_{label}.png')
        print(json.dumps(out),flush=True)
        return out

    try:
        wait(lambda:node.status is not None and node.position is not None,5,'status')
        session=session_for_run(str(node.status['run_id']),ROOT/'raw_photo')
        result['session']=str(session);x.focus();pump(1)
        result['before']={'position':node.position,'yaw':node.yaw,'status':node.status}
        if args.stage=='initial':
            x.tap('t');wait(lambda:node.status['flight_state']=='FLYING' and node.position[2]>.8,25,'takeoff')
            result['takeoff']={'position':node.position,'status':node.status}
            result['captures']=[capture('seated_initial')]
            result['keys']={}
            for key in ('w','s','a','d'):
                before=node.position;x.key(key,True);pump(.35);cmd=node.status.get('command_body_frame')
                x.key(key,False);pump(.6);result['keys'][key]={'before':before,'after':node.position,'command':cmd}
            yaw=node.yaw;x.warp(480,300);x.button(3,True)
            for px in (450,420,390,360,330,300,270,240):x.warp(px,300);pump(.07)
            x.button(3,False);pump(.6)
            result['mouse_yaw_delta']=angle_delta(node.yaw,yaw)
            assert result['mouse_yaw_delta']>.03
            result['captures'].append(capture('after_mouse_yaw'))
        elif args.stage=='view':
            if args.height is not None:
                assert .45<=args.height<=1.35
                key='r' if args.height>node.position[2] else 'f';x.key(key,True)
                wait(lambda:abs(node.position[2]-args.height)<.025,15,'height');x.key(key,False);pump(.6)
            if args.yaw is not None:
                delta=angle_delta(args.yaw,node.yaw);key='q' if delta>0 else 'e';x.key(key,True)
                wait(lambda:abs(angle_delta(args.yaw,node.yaw))<.035,25,'yaw');x.key(key,False);pump(.6)
            if args.forward:
                assert abs(args.forward)<=6
                from human_scene_import.dataset_capture.camera_pose_sampler import CameraPoseSampler
                sampler=CameraPoseSampler(AUDIT/'scene_geometry_config.yaml')
                travel=.25*args.forward + math.copysign(.12,args.forward)
                finish=(node.position[0]+travel*math.cos(node.yaw),node.position[1]+travel*math.sin(node.yaw))
                assert sampler._segment_clear(node.position[:2],finish,node.yaw,node.position[2]), 'unsafe test translation'
                key='w' if args.forward>0 else 's';x.key(key,True);pump(abs(args.forward));x.key(key,False);pump(.7)
            result['captures']=[capture(args.label)]
        elif args.stage=='focus':
            x.key('w',True);pump(.3);x.lose_focus();pump(.45);x.key('w',False)
            result['focus_lost_status']=node.status;result['focus_lost_intent']=node.intent
            assert not node.intent.get('focus',True)
            x.focus();pump(.4);x.tap('x');pump(.4)
        else:
            x.tap('l');wait(lambda:node.status['flight_state']=='STOPPED',25,'landing')
            result['landing']={'position':node.position,'status':node.status}
            assert not node.status['motors_enabled']
        result['passed']=True
    except Exception as exc:
        result.update(passed=False,error=repr(exc));raise
    finally:
        x.release_physical_inputs();pump(.2)
        (AUDIT/f'live_{args.stage}_{args.label}.json').write_text(json.dumps(result,indent=2))
        x.close();node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
