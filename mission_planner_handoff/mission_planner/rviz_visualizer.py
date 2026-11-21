"""Independent coverage layers and a screen-fixed legend in the RViz Image dock."""
import json
import math
import time
import numpy as np
from PIL import Image as PILImage, ImageDraw, ImageFont
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray
from .region_map import FRAME

LEVELS = ('low','middle','high')
GRIDS = ('occupancy','observation','search_priority')
LAYERS = (*GRIDS,'regions','next_viewpoint','auto_room/leg')
QOS = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
PALETTE = dict(obstacle=(.29,.32,.36), checked=(.14,.81,.43), unchecked=(.17,.49,.94),
               occluded=(1.,.82,.13), priority=(1.,.48,.03), viewpoint=(.75,.19,1.),
               estimate=(1.,0.,0.), bearing=(1.,.48,.03))


def point(v):
    return Point(x=float(v[0]),y=float(v[1]),z=float(v[2]))


def color(rgb, alpha):
    return ColorRGBA(r=float(rgb[0]),g=float(rgb[1]),b=float(rgb[2]),a=float(alpha))


def marker(ns,typ,frame_id=FRAME):
    m=Marker();m.header.frame_id=frame_id;m.ns=ns;m.type=typ;m.pose.orientation.w=1.
    m.color.a=1.
    return m


class Layers:
    def __init__(self,node,m,*,live=True):
        topics=(*LAYERS,*(grid+'/'+level for grid in GRIDS for level in LEVELS))
        self.pubs={k:node.create_publisher(MarkerArray,'/mission_planner/'+k,QOS) for k in topics}
        self.legend=node.create_publisher(Image,'/mission_planner/legend',QOS)
        self.small=ImageFont.truetype('DejaVuSans-Bold.ttf',14)
        self.bold=ImageFont.truetype('DejaVuSans-Bold.ttf',16)
        self.map = None
        self.run_id = None
        self.live = live
        self.room_status = None
        self.room_received = 0.
        self.stale_shown = False
        self.legend_context = None
        self.set_map(m)
        if live:
            node.create_subscription(String, '/mission_planner/auto_room/status', self.on_room_status, QOS)
            node.create_timer(1., self.expire_room_status)

    def set_map(self,m):
        if self.map is not None:
            self.clear()
        self.map = m
        self.room_status = None
        self.legend_context = None
        (x,y),(X,Y)=m.regions[m.region]['bounds']
        line=marker('current_room',Marker.LINE_STRIP,self.map.frame_id)
        line.points=[point([a,b,.065]) for a,b in [(x,y),(X,y),(X,Y),(x,Y),(x,y)]]
        line.scale.x=.045;line.color=color((.35,1,1),.90)
        self.send('regions',[line])
        self.tiles('occupancy',m.pilot & m.occupied,lambda i: PALETTE['obstacle'],.72)

    def on_room_status(self, message):
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if (not isinstance(status, dict) or not status.get('room_session_id')
                or not status.get('run_id') or status.get('region_id') != self.map.region
                or status.get('frame_id') != self.map.frame_id
                or status.get('map_source') != getattr(self.map, 'map_source', 'sdf_debug')
                or status.get('source_world_sha256') != self.map.sha
                or status.get('pose_source') != 'gazebo_ground_truth'):
            return
        if self.run_id and status['run_id'] != self.run_id:
            return
        self.room_status = status
        self.room_received = time.monotonic()
        if self.legend_context:
            self.draw_status()

    def expire_room_status(self):
        if (self.legend_context and self.room_status and self.run_id == self.room_status['run_id']
                and not self.stale_shown):
            if self.room_status.get('state') in ('SEARCHING','OBSERVING','REPLANNING','STOPPING'):
                if time.monotonic() - self.room_received > self.map.cfg['auto_room']['status_stale_s']:
                    self.draw_status()

    def draw_status(self):
        mode, state, checked, total, selected = self.legend_context
        room = self.room_status
        if not (self.live and mode == 'LIVE' and self.run_id and room and room['run_id'] == self.run_id):
            room = None
        active = room is not None and room.get('state') == 'SEARCHING'
        path = []
        stale = False
        if room is not None and room.get('state') in ('SEARCHING','OBSERVING','REPLANNING','STOPPING'):
            stale = time.monotonic() - self.room_received > self.map.cfg['auto_room']['status_stale_s']
        self.stale_shown = stale
        if active and not stale and isinstance(room.get('goal'),dict):
            start = room.get('start_xyz')
            end = room['goal'].get('xyz')
            if all(self.in_room(p) for p in (start,end)):
                leg = marker('checked_straight_leg', Marker.LINE_STRIP,self.map.frame_id)
                leg.points = [point(start), point(end)]
                leg.scale.x = .045
                leg.color = color((1.,1.,1.), .96)
                lifespan = self.map.cfg['auto_room']['status_stale_s']
                leg.lifetime.sec = int(lifespan)
                leg.lifetime.nanosec = round((lifespan-int(lifespan))*1e9)
                path.append(leg)
        self.send('auto_room/leg',path)
        self.draw_legend(mode,state,checked,total,selected,room,stale)

    def in_room(self, xyz):
        if not isinstance(xyz,(tuple,list)) or len(xyz)!=3:
            return False
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in xyz):
            return False
        return self.map.region_at(xyz) == self.map.region

    def tiles(self,name,mask,get_color,alpha):
        markers=[]
        for k,level in enumerate(LEVELS):
            idx=np.flatnonzero(mask & (self.map.indices[:,2]==k))
            m=marker(level,Marker.CUBE_LIST,self.map.frame_id);m.id=k;m.scale.x=m.scale.y=self.map.step*.60;m.scale.z=.018
            m.color.a=alpha
            for i in idx:
                m.points.append(point(self.map.xyz[i]))
                m.colors.append(color(get_color(i),alpha))
            markers.append(m)
            self.send(name+'/'+level,[m] if len(idx) else [])
        self.send(name,markers)  # Existing all-layer topic remains available to external readers.

    def send(self,key,markers):
        # In Jazzy, DELETEALL with a nonempty namespace clears only that namespace.
        # Each planner layer owns its own topic/display.
        clear=marker('',Marker.CUBE,self.map.frame_id);clear.action=Marker.DELETEALL
        self.pubs[key].publish(MarkerArray(markers=[clear,*markers]))

    def display(self,obs,decision,source):
        m=self.map
        self.tiles('observation',m.free,lambda i: PALETTE['checked' if obs.checked[i] else 'occluded' if obs.occluded[i] else 'unchecked'],.59)
        priority=obs.priority()
        def heat(i):
            t=float(priority[i])
            return tuple((1-t)*v+t*w for v,w in zip((.23,.23,.26),PALETTE['priority']))
        self.tiles('search_priority',m.free,heat,.76)
        selected=decision.get('selected')
        items=[]
        if selected:
            start=np.array(selected['xyz']);yaw=selected['yaw_rad']
            arrow=marker('recommended_body_pose',Marker.ARROW,self.map.frame_id)
            arrow.points=[point(start),point(start+.70*np.array([math.cos(yaw),math.sin(yaw),0]))]
            arrow.scale.x=.12;arrow.scale.y=.26;arrow.scale.z=.23;arrow.color=color(PALETTE['viewpoint'],1.)
            items.append(arrow)
        self.send('next_viewpoint',items)
        mode='REPLAY' if source.startswith('REPLAY') else 'LIVE'
        self.run_id = decision.get('run_id') if mode == 'LIVE' else None
        state = decision['state']
        if mode == 'LIVE' and state == 'SEARCH_COMPLETE':
            state = 'No remaining coverage goal'
        self.legend_context = (mode,state,int(obs.checked[m.free].sum()),int(m.free.sum()),selected)
        self.draw_status()

    def draw_legend(self,mode,state,count,total,selected,room,stale):
        lines = self.room_lines(room,stale) if room else []
        if room and room.get('pose_source') == 'gazebo_ground_truth':
            lines.append('Pose: Gazebo diagnostic ground truth')
        key_y = 96 if not lines else 38+19*len(lines)
        key_step = 26 if not lines else 20
        canvas=PILImage.new('RGB',(342,key_y+key_step*4+6),(26,30,38))
        d=ImageDraw.Draw(canvas);white=(239,242,246)
        map_source = self.map.cfg['map_source'].replace('_', ' ').upper()
        title = f"{mode}   ·   Room {self.map.region}   ·   {map_source}"
        d.text((10,6),title,font=self.bold,fill=white)
        if lines:
            for row,label in enumerate(lines):
                y = 30+19*row
                if label.startswith('Flight leg '):
                    d.line((10,y+9,23,y+9),fill='white',width=3)
                    d.text((29,y),label,font=self.small,fill=white)
                else:
                    d.text((10,y),label,font=self.small,fill=white)
        else:
            d.text((10,33),f"{state}    Coverage {count} / {total}",font=self.small,fill=white)
            coord=', '.join(f'{v:.2f}' for v in selected['xyz']) if selected else '—'
            d.text((10,57),f"Next view   {coord}"+(' m' if selected else ''),font=self.small,fill=white)
        d.line((9,key_y-7,333,key_y-7),fill=(80,88,96))
        entries=[('checked','Observed'),('unchecked','Unchecked'),('occluded','Occluded'),
                 ('obstacle','Obstacle'),('priority','High priority'),('viewpoint','Next viewpoint'),
                 ('estimate','3D estimate'),('bearing','Bearing only')]
        for j,(key,label) in enumerate(entries):
            x=10+(j%2)*165;y=key_y+(j//2)*key_step
            rgb=tuple(round(v*255) for v in PALETTE[key])
            if key=='estimate':d.ellipse((x,y,x+13,y+13),fill=rgb)
            elif key=='bearing':d.line((x,y+11,x+15,y+2),fill=rgb,width=3)
            elif key=='viewpoint':d.polygon([(x,y+4),(x+9,y+4),(x+9,y),(x+17,y+7),(x+9,y+14),(x+9,y+10),(x,y+10)],fill=rgb)
            else:d.rectangle((x,y,x+13,y+13),fill=rgb)
            d.text((x+24,y-3),label,font=self.small,fill=white)
        msg=Image(width=canvas.width,height=canvas.height,encoding='rgb8',step=canvas.width*3,data=canvas.tobytes())
        self.legend.publish(msg)

    def room_lines(self,room,stale):
        state = room.get('state')
        if stale:
            title = 'Status stream stale'
        elif state == 'SEARCH_COMPLETE':
            if room.get('zero_confirmed') is True and room.get('manual_control_ready') is True:
                return [f"ROOM {room['region_id']}   COVERAGE COMPLETE",
                        f"{room['checked_count']} / {room['eligible']}   ·   AUTO STOPPED",
                        'MANUAL CONTROL READY',
                        f"Views completed  {room.get('waypoints_completed', '—')}",
                        f"YOLO boxes  {room.get('detection_records', '—')}    3D tracks  {room.get('confirmed_targets', '—')}",
                        'Target census: unverified']
            title = 'Awaiting stop and manual readiness'
        elif state == 'DEFERRED':
            title = 'ROOM SEARCH DEFERRED'
        else:
            title = state or 'Awaiting state'
        checked,total = room.get('checked_count'),room.get('eligible')
        coverage = remaining = '—'
        if isinstance(checked,int) and isinstance(total,int) and 0 <= checked <= total and total:
            coverage = f'{checked}/{total} ({checked/total:.1%})'
            remaining = total-checked
        counts = room.get('remaining_counts')
        if not isinstance(counts,dict):
            counts = {}
        elapsed = room.get('elapsed_s')
        seconds = f'{elapsed:.0f} s' if isinstance(elapsed,(float,int)) and math.isfinite(elapsed) else '—'
        lines = [f'AUTO_ROOM   {title}', f'Coverage {coverage}   Left {remaining}',
                 f"Unreachable  {counts.get('UNREACHABLE','—')}    Unobservable  {counts.get('UNOBSERVABLE','—')}",
                 f"Reachable {counts.get('REACHABLE_OBSERVABLE','—')}   Occluded {counts.get('OCCLUDED','—')}   Unknown {counts.get('UNKNOWN','—')}",
                 f"Views completed  {room.get('waypoints_completed','—')}    Elapsed  {seconds}",
                 f"YOLO boxes  {room.get('detection_records','—')}    3D tracks  {room.get('confirmed_targets','—')}"]
        goal = room.get('goal')
        if not stale and isinstance(goal,dict) and self.in_room(goal.get('xyz')):
            xyz = ', '.join(f'{v:.2f}' for v in goal['xyz'])
            label = 'Flight leg' if state == 'SEARCHING' else 'Goal'
            lines.append(f"{label} #{goal.get('id','—')}    {xyz} m")
        if room.get('reason') and state in ('DEFERRED','FAILED','PAUSED','CANCELLED','STOPPING'):
            # Explicit stop reasons can contain a long enum identifier.
            reason = str(room['reason']).replace('_',' ').strip()
            while reason:
                split = len(reason)
                while split > 1 and self.small.getlength(reason[:split]) > 322:
                    split -= 1
                if split < len(reason):
                    word_end = reason.rfind(' ',0,split+1)
                    if word_end > 0:
                        split = word_end
                lines.append(reason[:split])
                reason = reason[split:].lstrip()
        return lines

    def clear(self):
        for key in self.pubs:self.send(key,[])
