"""One-command lifecycle manager for the existing single-drone applications."""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .common import LOG_ROOT, PROJECT_ROOT, RUNTIME_ROOT, control_topic, sha256_file
from .simulation import fixed_camera_information
from .supervisor import STATUS_QOS


def generated_mapping_config(out: Path, world: Path, model: Path = RUNTIME_ROOT / 'drone.sdf') -> Path:
    """Write the target-mapping config for one generated-world search run.

    The shared target_mapping/config.json describes MA52: its world hash, a level camera and the
    gazebo_world_debug frame. The mapping node drops every pose from a run whose world or camera
    differs from its config, so a generated world needs its own hash, the drone's real camera mount
    and the generated map's frame.
    """
    cfg = json.loads((PROJECT_ROOT / 'target_mapping/config.json').read_text(encoding='utf-8'))
    pose = fixed_camera_information(model)['pose_xyz_rpy']
    cfg.update(scene='generated', debug_frame='map', world_sha256=sha256_file(world),
               camera_pose_xyz_rpy=pose, camera_mount_rpy=pose[3:])
    path = out / 'target_mapping.generated.json'
    path.write_text(json.dumps(cfg, indent=2) + '\n', encoding='utf-8')
    return path


def generated_rviz_layout(out: Path, world: Path) -> Path:
    """Copy generated_world.rviz for one run, with the orbit view centred on the drone's spawn.

    The shared layout's focal point is fixed MA52 coordinates, which leaves a generated room in a
    corner of the view (or off screen). The spawn frame is in the world SDF the launcher verified.
    """
    layout = (PROJECT_ROOT / 'target_mapping/rviz/generated_world.rviz').read_text(encoding='utf-8')
    spawn = ET.parse(world).getroot().find("world/frame[@name='drone_spawn_0']")
    if spawn is not None and spawn.findtext('pose'):
        x, y = (float(v) for v in spawn.findtext('pose').split()[:2])
        focal = re.compile(r'(Focal Point:\n\s+X: )[-\d.]+(\n\s+Y: )[-\d.]+')
        layout, count = focal.subn(lambda m: f'{m.group(1)}{x:.2f}{m.group(2)}{y:.2f}', layout, count=1)
        if count != 1:
            raise ValueError('generated_world.rviz has no orbit focal point to centre')
    path = out / 'generated_world.rviz'
    path.write_text(layout, encoding='utf-8')
    return path


def validate_ma52_entities(run_id: str) -> None:
    """Confirm the scene service contains the supplied source entities, without fallback."""
    from .ma52_scene import SCENE_WORLD
    world = ET.parse(SCENE_WORLD).getroot().find('world')
    if world is None or world.get('name') != 'generated_world':
        raise RuntimeError('MA52 world name differs from the verified configuration')
    expected = {m.get('name') for m in world.findall('model')}
    expected.update(m.findtext('name') for m in world.findall('include'))
    deadline = time.monotonic() + 20
    last_error = ''
    while time.monotonic() < deadline:
        result = subprocess.run(['gz', 'service', '-s', '/world/generated_world/scene/info',
            '--reqtype', 'gz.msgs.Empty', '--reptype', 'gz.msgs.Scene', '--timeout', '4000', '--req', ''],
            capture_output=True, text=True, timeout=7)
        names = re.findall(r'^model \{\n  name: "([^"]+)"', result.stdout, re.MULTILINE)
        missing = sorted(expected - set(names))
        humans = sorted(n for n in names if n.startswith('human_'))
        drones = [n for n in names if n.startswith('drone_')]
        rooms = sorted({int(m.group(1)) for name in names if (m := re.fullmatch(r'room_(\d+)_floor', name))})
        expected_names = expected | {'drone_0'}
        if (result.returncode == 0 and set(names) == expected_names and len(names) == len(expected_names)
                and len(humans) == 52 and rooms == list(range(17)) and drones == ['drone_0']):
            evidence = {'world_name':world.get('name'), 'model_count':len(names), 'model_names':names,
                        'human_count':len(humans), 'region_count':len(rooms), 'region_ids':rooms,
                        'furniture_includes':len(world.findall('include')),
                        'drone_names':drones, 'missing_source_names':missing, 'scene_service_verified':True}
            path = LOG_ROOT / f'{run_id}_ma52_runtime_entities.json'
            path.write_text(json.dumps(evidence, ensure_ascii=False, indent=2), encoding='utf-8')
            print(f'[run] Gazebo entities verified: world={world.get("name")} models={len(names)} '
                  f'figures={len(humans)} regions={len(rooms)} furniture_includes={len(world.findall("include"))} '
                  f'drones={drones} manifest={path}', flush=True)
            return
        last_error = (f'code={result.returncode}, missing={missing[:6]}, '
                      f'unexpected={sorted(set(names) - expected_names)[:6]}, models={len(names)}, '
                      f'humans={len(humans)}, drones={drones}')
        time.sleep(.5)
    raise RuntimeError('MA52 runtime entity verification failed. Flight controls remain disabled: ' + last_error)


class Monitor(Node):
    def __init__(self):
        super().__init__(f'one_command_monitor_{os.getpid()}')
        self.run_id = None
        self.status = None
        self.status_at = 0.0
        self.image_at = 0.0
        self.clock_advanced_at = float('-inf')
        self.clock_value = None
        self.create_subscription(String, control_topic(0, 'status'), self._status, STATUS_QOS)
        self.create_subscription(Image, '/drone_0/image', self._image, qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.actions = self.create_publisher(String, control_topic(0, 'action'), 10)

    def bind_simulation(self, pid):
        if not self.run_id:
            path = LOG_ROOT / 'simulation_state.json'
            if path.is_file():
                state = json.loads(path.read_text())
                if state.get('active') and state.get('pid') == pid:
                    self.run_id = state['run_id']

    def _status(self, msg):
        try:
            status = json.loads(msg.data)
            if not self.run_id or status.get('run_id') != self.run_id:
                return
            self.status = status
            self.status_at = time.monotonic()
        except (TypeError, ValueError):
            pass

    def _image(self, msg):
        if msg.width == 640 and msg.height == 480 and len(msg.data):
            self.image_at = time.monotonic()

    def _on_clock(self, msg):
        value = msg.clock.sec * 1000000000 + msg.clock.nanosec
        if self.clock_value is None or value < self.clock_value:
            self.clock_advanced_at = float('-inf')
        elif value > self.clock_value:
            self.clock_advanced_at = time.monotonic()
        self.clock_value = value

    def ready(self):
        now = time.monotonic()
        return bool(self.status and now - self.status_at < 1 and now - self.image_at < 1.5
                    and now - self.clock_advanced_at < 1.5
                    and self.status.get('origin_ready') and self.status.get('pose_fresh')
                    and not self.status.get('fatal_error') and not self.status.get('external_command_fault'))

    def action(self, name):
        event = {'action': name, 'event_id': 'run_manager:' + uuid.uuid4().hex,
                 'run_id': self.run_id, 'issued': time.monotonic()}
        self.actions.publish(String(data=json.dumps(event)))


def shutdown_flight(node, sim, operator_enabled, restore_keyboard):
    """Return the evidence for shutdown. Keep flight support alive if touchdown is unknown."""
    started = time.monotonic()
    last_land = -float('inf')
    cancel_sent = False
    supervisor_seen = bool(node.status)
    supervisor_name = f'manual_flight_supervisor_drone_0_{sim.pid}'
    while sim.poll() is None and time.monotonic()-started < 90.0:
        node.bind_simulation(sim.pid)
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        status = node.status or {}
        supervisor_seen = supervisor_seen or bool(status) or supervisor_name in node.get_node_names()
        fresh = node.status_at >= started and now-node.status_at < 1.5
        if not fresh:
            if not operator_enabled and not supervisor_seen and now-started >= 4.0:
                return 'PREARM_NO_OPERATOR'
            continue
        if status.get('flight_state') == 'STOPPED' and status.get('motors_enabled') is False:
            if not cancel_sent:
                node.action('stop')
            return 'CONFIRMED_STOPPED'
        if not cancel_sent:
            # X would cancel a descent already accepted by the Supervisor.
            if status.get('flight_state') != 'LANDING':
                node.action('stop')
            cancel_sent = True
        if (status.get('motors_enabled') and status.get('flight_state') != 'LANDING'
                and now-last_land > 4.0):
            restore_keyboard()
            print('[run] Airborne. Press L to land. The launcher is also requesting a controlled landing.', flush=True)
            node.action('land')
            last_land = now
    return 'SIMULATION_EXITED' if sim.poll() is not None else 'LANDING_UNCONFIRMED'


def run_all(args):
    if args.drones != 1:
        raise ValueError('The integrated launcher supports one drone')
    if args.detect and not args.weights.expanduser().is_file():
        raise ValueError(f'Model weights not found: {args.weights}')
    search = None
    if getattr(args, 'search', False):
        from .search_launch import SearchLaunch
        search = SearchLaunch(args)
    interrupted = None
    children = {}
    node = None
    previous = {}
    failure = None
    shutdown_basis = 'NOT_STARTED'
    sim = None

    def request_exit(signum, frame):
        nonlocal interrupted
        interrupted = signum
        print('Shutdown requested. Cancelling motion and waiting for a confirmed landing.', flush=True)

    def start(name, command, *, app=True, pass_fds=(), env=None):
        argv = [sys.executable, str(PROJECT_ROOT / 'main.py'), *command] if app else command
        if search:
            p = search.spawn(name, argv, pass_fds, env=env)
        else:
            print(f'[run] Starting {name}: {command}', flush=True)
            process_env = os.environ.copy()
            if env:
                process_env.update(env)
            p = subprocess.Popen(argv, cwd=PROJECT_ROOT, start_new_session=True, env=process_env)
        children[name] = p
        return p

    def stop(name):
        p = children.get(name)
        if p is None or p.poll() is not None:
            return
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            p.terminate()
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill(); p.wait(timeout=5)

    def pump():
        if interrupted:
            raise InterruptedError
        for name, child in children.items():
            if child.poll() is not None:
                if name == 'capture' and child.returncode == 0:
                    print('[run] Camera window closed. Cancelling motion and checking for landing.', flush=True)
                    raise InterruptedError
                detail=''
                if search:
                    log=search.out/(name+'.log')
                    if log.is_file():
                        with log.open('rb') as f:
                            f.seek(max(0,log.stat().st_size-2048))
                            lines=f.read().decode(errors='replace').splitlines()
                        detail=f': {lines[-1] if lines else log}'
                raise RuntimeError(f'{name} process exited with code {child.returncode}{detail}')
        rclpy.spin_once(node, timeout_sec=.1)
        if search:
            search.relay()

    def wait_for(condition, seconds, explanation):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            pump()
            if condition():
                return
        raise RuntimeError('Timed out waiting for '+explanation)

    def sim_ready():
        node.bind_simulation(sim.pid)
        return node.ready() and (not search or time.monotonic()-search.info_at<1.5)

    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[sig] = signal.signal(sig, request_exit)
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        node = Monitor()
        if search:
            search.preflight(node)
        sim_cmd = ['simulate', '--scene', args.scene, '--drones', '1']
        world_file = search.world_file if search else getattr(args, 'world_file', None)
        if args.scene == 'generated' and world_file:
            sim_cmd += ['--world-file', str(Path(world_file).expanduser().resolve())]
        if args.no_gui:
            sim_cmd.append('--no-gui')
        sim = start('simulation', sim_cmd)
        wait_for(sim_ready,120,'/clock, 640×480 RGB, CameraInfo, pose and supervisor from the same run')
        print('[run] /clock, 640×480 RGB, drone_0 pose and supervisor are ready.',flush=True)
        if args.scene=='ma52':
            validate_ma52_entities(node.run_id)
        elif args.scene=='generated':
            print('[run] Generated world mode: skipping MA52-specific entity validation.',flush=True)
        if search:
            search.log('SIM_READY',run_id=node.run_id)
            backend_env = {}
            if args.scene == 'generated':
                backend_env['GENERATED_WORLD_PATH'] = str(search.world_file)
                backend_env['GENERATED_TARGET_MAPPING_CONFIG'] = str(generated_mapping_config(search.out, search.world_file))
                # The mapping node runs its own detector; give it the run's checkpoint (chameleon by default).
                backend_env['TARGET_MAPPING_WEIGHTS'] = str(search.weights)
            start('backend',['bash','mission_planner/view.sh','live','--managed-backend',
                             str(search.out/'backend'),str(search.lock.fileno())],
                  app=False,pass_fds=(search.lock.fileno(),), env=backend_env)
            wait_for(search.backend_ready,150,'a live MA52 exposure, 3D map, pose, TF and waypoint executor (see backend/*.log)')
            search.log('PLANNER_READY',run_id=node.run_id,region=search.frame['region_id'],
                       frame=search.frame['frame_id'],stamp_ns=search.frame['stamp_ns'],
                       map_source=search.frame['map_source'],pose_source=search.frame['pose_source'],
                       cmd_publishers=search.owners('/drone_0/cmd_vel'),tf_publishers=search.owners('/tf_static'))
            search.existing_map_readers = {bytes(entry.endpoint_gid) for entry in node.get_subscriptions_info_by_topic('/target_mapping_3d/simulation_map')}
            if not args.no_gui:
                layout = (str(generated_rviz_layout(search.out, search.world_file)) if args.scene == 'generated'
                          else 'target_mapping/rviz/target_mapping_3d.rviz')
                start('rviz',['rviz2','-d',layout],app=False)
        if not args.no_gui:
            start('keyboard',['keyboard','--drone','0'])
            wait_for(lambda:node.ready() and node.status.get('keyboard_active'),12,'keyboard heartbeat')
        cmd = ['capture', '--drone', '0']
        if not args.no_gui:
            cmd.append('--integrated-mouse')
        if args.detect:
            cmd += ['--detect', '--weights', str(args.weights.expanduser().resolve()), '--conf', str(args.conf),
                    '--imgsz', str(args.imgsz), '--device', args.device, '--detect-fps', str(args.detect_fps)]
        start('capture',cmd)
        if search:
            if not args.no_gui:
                wait_for(lambda:search.detecting and node.ready() and search.backend_ready()
                         and search.rviz_subscribed(),
                         150,'the RViz map subscription and a completed camera inference (see rviz.log and capture.log)')
            else:
                wait_for(lambda:search.detecting and node.ready() and search.backend_ready(),
                         150,'the backend and a completed camera inference (see backend/*.log and capture.log)')
            search.log('MANUAL READY', run_id=node.run_id, message='Focus the camera window. Press T to take off, H to search after hovering and L to land.')
        if not args.no_gui:
            print('[run] In the camera window, press M to switch between Q/E and right-drag yaw. Press L to land before exiting.',flush=True)
        while not interrupted:
            pump()
    except InterruptedError:
        pass
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
        failure=str(exc)
        print('[run] '+failure,file=sys.stderr,flush=True)
    finally:
        if node is not None and sim is not None:
            if search:
                search.log('STOPPING', run_id=node.run_id, reason=failure or 'operator/window exit')
            def restore_keyboard():
                k = children.get('keyboard')
                if k is None or k.poll() is not None:
                    start('keyboard',['keyboard','--drone','0'])
            shutdown_basis = shutdown_flight(node, sim, 'keyboard' in children, restore_keyboard)
            if shutdown_basis == 'CONFIRMED_STOPPED':
                print('[run] Supervisor confirmed STOPPED with motors_enabled=false. Cleaning up.',flush=True)
            elif shutdown_basis == 'PREARM_NO_OPERATOR':
                print('[run] Startup stopped before controls were enabled and no supervisor was found. Cleaning up this run.',flush=True)
            else:
                failure = failure or shutdown_basis
                print('[run] Landing confirmation missing for this run:'+shutdown_basis,file=sys.stderr,flush=True)
        preserve = shutdown_basis == 'LANDING_UNCONFIRMED'
        for name in ('backend','rviz','capture','keyboard','simulation'):
            if preserve and name in {'simulation','keyboard','capture'}:
                continue
            stop(name)
        if search:
            search.log('EXIT',run_id=node.run_id if node else None,error=failure,grounded=(True if shutdown_basis=='CONFIRMED_STOPPED' else None),
                       shutdown_basis=shutdown_basis,
                       children={k:{'pid':p.pid,'returncode':p.poll()} for k,p in children.items()})
            search.close()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        for sig, old in previous.items():
            signal.signal(sig,old)
    return int(failure is not None)
