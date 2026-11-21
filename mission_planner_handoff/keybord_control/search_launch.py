"""Readiness and evidence for the staged, single-owner MA52 operator launch."""
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import rclpy
import yaml
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from .common import PROJECT_ROOT, LOG_ROOT, RUNTIME_ROOT, load_project_config, sha256_file, utc_now
from .ma52_scene import AUDITED_WORLD_SHA256, SCENE_WORLD



CMD = '/drone_0/cmd_vel'
ACTUATOR = '/manual_control/drone_0/actuator/cmd_vel'
REQUEST = '/manual_control/drone_0/auto_request'
PLAN = '/mission_planner/live_viewpoint'
MAP = '/target_mapping_3d/simulation_map'
INSPECTION = '/target_mapping/inspection_frame'
TF_PARENTS = {'drone_0/camera_sensor_frame':'drone_0/base_link',
              'drone_0/camera_optical_frame':'drone_0/camera_sensor_frame',
              'target_mapping/simulation_map_anchor':'gazebo_world_debug',
              'target_mapping/debug_anchor':'gazebo_world_debug'}


class SearchLaunch:
    def __init__(self, args):
        if args.scene not in ('ma52', 'generated') or not args.detect:
            raise ValueError('The full search launcher requires --scene ma52 or --scene generated with --detect')
        self.scene = args.scene
        world_file = getattr(args, 'world_file', None)
        self.world_file = (world_file.expanduser().resolve() if self.scene == 'generated' and world_file
                           else (RUNTIME_ROOT / 'world.sdf').resolve() if self.scene == 'generated' else None)
        self.weights = args.weights.expanduser().resolve()
        self.no_gui = args.no_gui
        self.config = load_project_config()
        self.domain = self.config['ros_domain_id']
        os.environ['TARGET_MAPPING_ROS_DOMAIN_ID'] = str(self.domain)
        output_root = PROJECT_ROOT / 'mission_planner' / 'outputs'
        output_root.mkdir(parents=True, exist_ok=True)
        self.out = Path(tempfile.mkdtemp(prefix=time.strftime('search_%Y%m%dT%H%M%SZ_',time.gmtime()),
                                         dir=output_root))
        self.lock = None
        self.info_at = -math.inf
        self.frame = {}
        self.tf_owners = {}
        self.map_topic = MAP if self.scene == 'ma52' else '/mission_planner/occupancy/middle'
        self.tf_parents = dict(TF_PARENTS)
        if self.scene == 'generated':
            self.tf_parents.pop('target_mapping/simulation_map_anchor', None)
            self.tf_parents['target_mapping/debug_anchor'] = 'map'
        self.node = None
        self.processes = {}
        self.log_offsets = {}
        self.detecting = False
        self.log('PREFLIGHT', output=str(self.out), domain=self.domain, gz_partition=self.config['gz_partition'], scene=self.scene)

    def log(self, stage, **details):
        print('[search] '+stage+' '+json.dumps(details,ensure_ascii=False), flush=True)
        with (self.out/'lifecycle.jsonl').open('a') as f:
            f.write(json.dumps(dict(utc=utc_now(), stage=stage, **details),ensure_ascii=False)+'\n')

    def preflight(self, node):
        self.node = node
        for program in ('ros2','gz','rviz2'):
            if not shutil.which(program):
                raise RuntimeError(f'Required executable not found: {program}')
        # Only require display when GUI is enabled
        if not self.no_gui and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
            raise RuntimeError('RViz and the camera window require a graphical display')
        for f in ('.venv-yolo/bin/python',self.weights,'target_mapping/config.json',
                  'mission_planner/config.yaml','target_mapping/config/3d_map_config.yaml',
                  'target_mapping/rviz/target_mapping_3d.rviz'):
            if not (PROJECT_ROOT/f).is_file():
                raise FileNotFoundError(PROJECT_ROOT/f)
        cfg=yaml.safe_load((PROJECT_ROOT/'mission_planner/config.yaml').read_text())
        map_cfg=yaml.safe_load((PROJECT_ROOT/'target_mapping/config/3d_map_config.yaml').read_text())
        
        # For MA52, validate the world file; for generated, skip
        if self.scene == 'ma52':
            if (cfg['map_source'] != 'sdf_debug' or (PROJECT_ROOT/map_cfg['world_file']).resolve()!=SCENE_WORLD.resolve()
                    or map_cfg['world_sha256']!=AUDITED_WORLD_SHA256 or sha256_file(SCENE_WORLD)!=AUDITED_WORLD_SHA256):
                raise RuntimeError('The MA52 world and SDF_DEBUG map configuration disagree')
        else:  # generated
            if cfg['map_source'] != 'sdf_debug':
                raise RuntimeError('Generated world mode requires sdf_debug map source')
        
        self.lock = open(f'/tmp/ma52-live-view-{os.getuid()}-{self.domain}.lock','a+')
        try:
            fcntl.flock(self.lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'A live planner or search launcher already owns domain {self.domain}. Duplicate launch refused.') from exc
        # Old manual launches use this exact simulation lock too. The simulator acquires it again atomically.
        LOG_ROOT.mkdir(parents=True, exist_ok=True)
        with (LOG_ROOT/'simulate.lock').open('a+') as f:
            try:
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError('Project Gazebo or flight supervisor is already running. Search launch refused.') from exc

        node.create_subscription(CameraInfo,'/drone_0/camera_info',self.camera_info,qos_profile_sensor_data)
        node.create_subscription(String,PLAN,self.on_plan,5)
        node.create_subscription(TFMessage, '/tf_static', self.on_tf, QoSProfile(depth=50,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        services = subprocess.run(['gz','service','-l'],capture_output=True,text=True,timeout=10,check=True)
        if any(s.startswith('/world/') for s in services.stdout.splitlines()):
            raise RuntimeError('A Gazebo world is already running in the configured GZ_PARTITION')
        deadline = time.monotonic()+1.3
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            conflict = [s for s in ('/clock',CMD,ACTUATOR,REQUEST,PLAN,self.map_topic,INSPECTION) if node.count_publishers(s)]
            if conflict or self.tf_owners:
                raise RuntimeError(f'Project topics or TF frames already have owners in this ROS domain: {conflict} {list(self.tf_owners)}')
        self.prior_tf_publishers = self.owners('/tf_static')
        if self.scene == 'ma52':
            self.log('PREFLIGHT_OK', world_sha256=AUDITED_WORLD_SHA256)
        else:
            self.log('PREFLIGHT_OK', scene='generated')

    def camera_info(self, msg):
        if (msg.header.frame_id=='drone_0/camera_optical_frame' and msg.width==640 and msg.height==480
                and msg.k[0]>0 and msg.k[4]>0):
            self.info_at=time.monotonic()

    def on_plan(self,msg):
        self.frame=json.loads(msg.data)

    def on_tf(self,msg):
        for t in msg.transforms:
            child=t.child_frame_id
            if child in self.tf_parents:
                self.tf_owners.setdefault(child,set()).add(t.header.frame_id)

    def owners(self, topic):
        return [p.node_name for p in self.node.get_publishers_info_by_topic(topic)]

    def backend_ready(self):
        p=self.frame
        expected_sha = (AUDITED_WORLD_SHA256 if self.scene == 'ma52' else
                        sha256_file(getattr(self, 'world_file', RUNTIME_ROOT / 'world.sdf')))
        expected_frame = 'gazebo_world_debug' if self.scene == 'ma52' else 'map'
        expected_map = 'sdf_debug' if self.scene == 'ma52' else 'generated_sdf'
        if not (self.node.ready() and p.get('run_id')==self.node.run_id
                and p.get('source')=='LIVE_RGB_SIM_POSE_DEBUG' and p.get('map_source')==expected_map
                and p.get('pose_source')=='gazebo_ground_truth' and p.get('frame_id')==expected_frame
                and p.get('source_world_sha256')==expected_sha and p.get('eligible',0)>0
                and 0<=time.monotonic()-p.get('exposure_monotonic',0)<2.8):
            return False
        info=self.out/'backend/verified_world.json'
        manifest=self.out/'backend/geometry_manifest.json'
        if not info.exists() or (self.scene == 'ma52' and not manifest.exists()):
            return False
        world=json.loads(info.read_text())
        launched_path = Path(world.get('launched', '')).resolve()
        launched_hash = sha256_file(launched_path) if launched_path.is_file() else None
        selection = 'ma52' if self.scene == 'ma52' else 'generated'
        archive = PROJECT_ROOT / 'current_others/logs' / f"{self.node.run_id}_{selection}_launched.sdf"
        archived_hash = sha256_file(archive) if archive.is_file() else None
        if self.scene == 'ma52':
            manifest_data = json.loads(manifest.read_text())
            if not (world['run_id']==self.node.run_id and world['launched_sha256']==p.get('input_launched_sha256')
                    and world['launched_sha256']==launched_hash and world['launched_sha256']==archived_hash
                    and manifest_data['world_sha256']==AUDITED_WORLD_SHA256):
                raise RuntimeError('Launched scene differs from the planner or map source')
        else:
            if not (world['run_id']==self.node.run_id and world['sha256']==expected_sha
                    and world['launched_sha256']==p.get('input_launched_sha256')
                    and world['launched_sha256']==launched_hash and world['launched_sha256']==archived_hash):
                raise RuntimeError('Launched scene differs from the planner or map source')
        sim_owner=f"manual_flight_supervisor_drone_0_{self.processes['simulation'].pid}"
        map_owner = 'simulation_3d_map' if self.scene == 'ma52' else 'mission_planner_inspection'
        expected={CMD:sim_owner,ACTUATOR:sim_owner,REQUEST:'ma52_single_view_executor',
                  PLAN:'mission_planner_inspection',self.map_topic:map_owner,INSPECTION:'target_mapping_pilot'}
        for topic, name in expected.items():
            owners=self.owners(topic)
            if '_NODE_NAME_UNKNOWN_' in owners:
                return False
            if owners and owners!=[name]:
                raise RuntimeError(f'Conflicting publishers on {topic}: {owners}')
            if not owners:
                return False
        tf_nodes = [f"camera_compat_drone_0_{self.processes['simulation'].pid}", 'target_mapping_pilot']
        if self.scene == 'ma52':
            tf_nodes.append('simulation_3d_map')
        actual = sorted(self.owners('/tf_static'))
        expected_tf = sorted(self.prior_tf_publishers + tf_nodes)
        bridge_topics = ('/clock','/drone_0/image','/drone_0/camera_info','/evaluation/drone_0/ground_truth')
        bridge_sources = [self.owners(t) for t in bridge_topics]
        if any(len(writers)>1 for writers in bridge_sources):
            raise RuntimeError(f'Conflicting simulator sensor or pose publishers: {dict(zip(bridge_topics,bridge_sources))}')
        if not all(writers and writers == bridge_sources[0] for writers in bridge_sources):
            return False
        if (any(actual.count(n)>1 for n in tf_nodes) or
                any(parents != {self.tf_parents[child]} for child,parents in self.tf_owners.items())):
            raise RuntimeError('Duplicate camera or map TF publisher')
        return actual == expected_tf and self.tf_owners.keys() == self.tf_parents.keys()

    def rviz_subscribed(self):
        # Jazzy RViz uses the ROS node "rviz" for its displays, independently
        # of the executable/logger name "rviz2". Exclude earlier subscribers.
        return any(ep.node_name in ('rviz', 'rviz2') and bytes(ep.endpoint_gid) not in self.existing_map_readers
                   for ep in self.node.get_subscriptions_info_by_topic(self.map_topic))

    def spawn(self, name, command, pass_fds=(), env=None):
        self.log('START', child=name, command=list(map(str,command)))
        process_env = os.environ.copy()
        if env:
            process_env.update(env)
        with (self.out/(name+'.log')).open('ab') as log:
            process=subprocess.Popen(command,cwd=PROJECT_ROOT,start_new_session=True,pass_fds=pass_fds,
                                     stdout=log,stderr=subprocess.STDOUT,env=process_env)
        self.processes[name]=process
        return process

    def lines(self, name, path):
        if not path.exists():
            return []
        with path.open('rb') as f:
            f.seek(self.log_offsets.get(name,0))
            data=f.read()
            end=data.rfind(b'\n')+1
            self.log_offsets[name]=f.tell()-len(data)+end
        return data[:end].decode(errors='replace').splitlines()

    def relay(self):
        for s in self.lines('executor',self.out/'backend/executor.log'):
            i=s.find('[AUTO_ROOM]')
            if i>=0:
                print(s[i:],flush=True)
        for s in self.lines('mapping',self.out/'backend/mapping.log'):
            if '[YOLO] DETECTION ERROR:' in s:
                raise RuntimeError('Target mapping node: '+s.strip())
        for s in self.lines('capture',self.out/'capture.log'):

            if s.startswith('[DETECTION] '):
                metric=json.loads(s[len('[DETECTION] '):])
                if metric.get('error'):
                    raise RuntimeError('Camera YOLO error:'+str(metric['error']))
                self.detecting=metric['status']=='READY' and metric['completed_frames']>0 and metric.get('camera_fps',0)>0

    def close(self):
        if self.lock is not None:
            self.lock.close()
