"""Opt-in X11 test of the real MA52 simulator. One completed G flight per invocation."""
import argparse
import ctypes
import json
import math
from pathlib import Path
import re
import subprocess
import time

import rclpy
from std_msgs.msg import String
from PIL import ImageGrab
from current_others.tests.gui_native_event_probe import X11Input,Observer,session_for_run
from keybord_control.common import apply_project_environment,write_json_atomic
from mission_planner.region_map import ROOT

class PilotInput(X11Input):
    """Use native focus directly on a nested X server without a window manager."""
    def focus(self):
        wm=subprocess.check_output(['xprop','-root','_NET_SUPPORTING_WM_CHECK'],text=True)
        if 'window id #' in wm:
            return super().focus()
        self.x11.XMapRaised(self.display,self.window)
        self.x11.XSync(self.display,0)
        self.x11.XSetInputFocus(self.display,self.window,2,0)
        self.x11.XSync(self.display,0)
        if self.other_window:
            self.x11.XDestroyWindow(self.display,self.other_window)
            self.other_window=0
        self.warp(480,390)
        self.button(1,True)
        self.button(1,False)

    def lose_focus(self):
        super().lose_focus()
        self.x11.XSetInputFocus(self.display,self.other_window,2,0)
        self.x11.XSync(self.display,0)

def screenshot(x11,path):
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    row=next(line for line in tree.splitlines() if ' - RViz"' in line and '("rviz2" "rviz2")' in line)
    rviz_id=re.search('0x[0-9a-f]+',row).group()
    old=x11.window
    try:
        x11.x11.XIconifyWindow.argtypes=[ctypes.c_void_p,ctypes.c_ulong,ctypes.c_int]
        x11.x11.XIconifyWindow(x11.display,old,0)
        x11.x11.XSync(x11.display,0)
        x11.window=int(rviz_id,16)
        x11.focus()
        time.sleep(1.)
        attrs=subprocess.check_output(['xwininfo','-id',rviz_id],text=True)
        x,y,w,h=[int(re.search(k+r':\s*(-?\d+)',attrs).group(1)) for k in ('Absolute upper-left X','Absolute upper-left Y','Width','Height')]
        ImageGrab.grab(bbox=(x,y,x+w,y+h)).save(path)
    finally:
        x11.window=old
        x11.focus()

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['near','recommended'])
    parser.add_argument('out',type=Path)
    parser.add_argument('--regression-only',type=Path,help='reuse a successful execution.json from this live run')
    a=parser.parse_args()
    apply_project_environment()
    a.out.mkdir(exist_ok=True,parents=True)
    rclpy.init()
    n=Observer()
    views=[];states=[];commands=[]
    def observe(msg):
        views.append(json.loads(msg.data))
        if len(views)>5:views.pop(0)
    def controls(msg):
        s=json.loads(msg.data)
        states.append((time.monotonic(),s['control_mode'],s['auto_task_id'],s['flight_state']))
        if s.get('auto_task_id'):
            commands.append(list(s['command_body_frame'].values()))
    n.create_subscription(String,'/mission_planner/live_viewpoint',observe,5)
    n.create_subscription(String,'/manual_control/drone_0/status',controls,5)
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.015)
    def until(fn,seconds,label):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if fn():return
            pump(.04)
        raise RuntimeError('timeout: '+label+' | '+str(n.status))
    r={};x=None
    def write():write_json_atomic(a.out/'probe.json',r)
    def eligible():
        return views and views[-1].get('selected') and views[-1].get('source')=='LIVE_RGB_SIM_POSE_DEBUG' and time.monotonic()-views[-1]['exposure_monotonic']<1.8
    def start():
        until(eligible,12,'fresh recommendation')
        x.tap('g')
        until(lambda: (n.status or {}).get('auto_task_id'),2,'G grant')
        return n.status['auto_task_id']
    def read_summary(token):
        f=ROOT/'mission_planner/outputs/auto_runs'/r['run_id']/token/'execution.json'
        return json.loads(f.read_text()) if f.exists() else None
    def released(token):
        until(lambda: not n.status.get('auto_task_id') and read_summary(token),6,'task released and flushed')
        return read_summary(token)['reason']
    try:
        until(lambda:n.status and n.status.get('origin_ready') and n.status['keyboard_active'] and views and views[-1].get('source')=='LIVE_RGB_SIM_POSE_DEBUG',65,'ready')
        r['run_id']=n.status['run_id']
        r['publisher_owners']={t:[i.node_name for i in n.get_publishers_info_by_topic(t)] for t in (
            '/drone_0/cmd_vel','/manual_control/drone_0/actuator/cmd_vel','/manual_control/drone_0/auto_request')}
        until(lambda: all(n.get_publishers_info_by_topic(t) and all(i.node_name!='_NODE_NAME_UNKNOWN_' for i in n.get_publishers_info_by_topic(t)) for t in r['publisher_owners']),10,'DDS publisher names')
        r['publisher_owners']={t:[i.node_name for i in n.get_publishers_info_by_topic(t)] for t in r['publisher_owners']}
        if not all(len(owners)==1 for owners in r['publisher_owners'].values()):raise RuntimeError('publisher ownership')
        until(lambda:'Collaborative UAV Search' in subprocess.check_output(['xwininfo','-root','-tree'],text=True),25,'camera window')
        x=PilotInput()
        x.focus();pump(.7)
        if n.status['flight_state']!='STOPPED':raise RuntimeError('fresh grounded aircraft required')
        x.tap('g');pump(.45)
        if n.status['auto_task_id']:raise RuntimeError('grounded G accepted')
        r['ground_rejection']=n.status.get('auto_reason')
        x.tap('t')
        until(lambda:n.status['flight_state']=='FLYING',20,'T takeoff');pump(1.8)
        r['takeoff_xyz']=n.position
        if a.regression_only:
            reference=json.loads(a.regression_only.read_text())
            if not reference['success'] or reference['run_id']!=r['run_id']:
                raise RuntimeError('regression needs evidence from this live run')
            r['previous_successful_execution']=str(a.regression_only.resolve())
        else:
            token=start();r['task_id']=token;write()
            until(lambda:read_summary(token),129,'single waypoint result')
            result=read_summary(token)
            r['waypoint_success']=result['success'];r['waypoint_reason']=result['reason'];write()
            if not result['success']:raise RuntimeError(result['reason'])
            until(lambda:not n.status['auto_task_id'],2,'release after exposure')
            screenshot(x,a.out/'rviz_live.png')
            pump(.65)
            r['phases']=list(dict.fromkeys(s[1] for s in states if s[2]==token))
            r['max_auto_commands']={'xy_mps':max(math.hypot(c[0],c[1]) for c in commands),
                                    'z_mps':max(abs(c[2]) for c in commands),'yaw_radps':max(abs(c[3]) for c in commands)}
            session=session_for_run(r['run_id'],ROOT/'raw_photo')
            existing=set(session.glob('images/*'))
            x.tap('space')
            until(lambda:set(session.glob('images/*'))-existing,6,'Space RGB')
            r['capture']=str(next(iter(set(session.glob('images/*'))-existing)))
        if a.stage=='recommended':
            actions=[('x','X'),('w','manual'),('focus','focus'),('m','M')]
            for key,label in actions:
                pump(.7);token2=start()
                until(lambda:n.status['control_mode'] in ('AUTO_NAVIGATING','AUTO_ALIGNING'),4,'accepted motion')
                pump(.25)
                if key=='focus':x.lose_focus()
                else:x.tap(key,.09)
                r['cancel_'+label]=released(token2)
                pump(.35)
                r['zero_after_'+label]=max(abs(v) for v in n.status['command_body_frame'].values())==0
                if key=='focus':x.focus();pump(.6)
            # Keyboard axes and direction; each short pulse is followed by a release.
            if n.status['mouse_yaw_active']:x.tap('m');pump(.5)
            for key,field,sign in [('w','forward_x_mps',1),('s','forward_x_mps',-1),('a','left_y_mps',1),
                 ('d','left_y_mps',-1),('q','yaw_z_radps',1),('e','yaw_z_radps',-1),
                 ('r','up_z_mps',1),('f','up_z_mps',-1)]:
                x.key(key,True)
                try:
                    until(lambda:n.status['command_body_frame'][field]*sign>.025,1,'native '+key)
                    r['key_'+key]=n.status['command_body_frame'][field]
                finally:x.key(key,False)
                pump(.45)
            x.tap('m');until(lambda:n.status['mouse_yaw_active'],2,'mouse mode')
            x.warp(480,350);x.button(3,True)
            try:
                for i in range(6):x.warp(465-i*12,350);pump(.055)
                r['right_drag_yaw_radps']=n.status['command_body_frame']['yaw_z_radps']
                if r['right_drag_yaw_radps']<=0:raise RuntimeError('mouse yaw')
            finally:x.button(3,False)
            pump(.55)
            token2=start();until(lambda:n.status['control_mode'].startswith('AUTO_') and n.status['control_mode']!='AUTO_PENDING',4,'L trial')
            x.tap('l');r['cancel_L']=released(token2)
        else:x.tap('l')
        until(lambda:n.status['flight_state']=='STOPPED' and not n.status['motors_enabled'],35,'controlled landing')
        r['landing_xyz']=n.position;r['motors_enabled_after_landing']=n.status['motors_enabled']
        r['status']='PASS'
    except Exception as e:
        r.update(status='FAIL',error=str(e));print('probe error',e,flush=True)
        raise
    finally:
        if x:
            try:
                if n.status and n.status['flight_state']!='STOPPED':
                    x.focus();pump(.5);x.tap('l')
                    until(lambda:n.status['flight_state']=='STOPPED',38,'cleanup landing')
                    r['cleanup_landed']=True
            finally:x.close()
        write()
        n.destroy_node();rclpy.try_shutdown()
    print(a.stage,r['status'],r['run_id'],flush=True)
if __name__=='__main__':main()
