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

from .common import LOG_ROOT, PROJECT_ROOT, control_topic
from .supervisor import STATUS_QOS


def validate_ma52_entities(run_id: str) -> None:
    """Confirm the scene service contains the supplied source entities, without fallback."""
    from .ma52_scene import SCENE_WORLD
    world = ET.parse(SCENE_WORLD).getroot().find('world')
    if world is None or world.get('name') != 'generated_world':
        raise RuntimeError('ma52 世界名称不符合已验证的配置')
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
        if result.returncode == 0 and not missing and len(humans) == 52 and rooms == list(range(17)) and drones == ['drone_0']:
            evidence = {'world_name':world.get('name'), 'model_count':len(names), 'model_names':names,
                        'human_count':len(humans), 'region_count':len(rooms), 'region_ids':rooms,
                        'furniture_includes':len(world.findall('include')),
                        'drone_names':drones, 'missing_source_names':missing, 'scene_service_verified':True}
            path = LOG_ROOT / f'{run_id}_ma52_runtime_entities.json'
            path.write_text(json.dumps(evidence, ensure_ascii=False, indent=2), encoding='utf-8')
            print(f'[run] Gazebo实体树已核实: world={world.get("name")} 模型={len(names)} '
                  f'人物={len(humans)} 区域={len(rooms)} 家具引用={len(world.findall("include"))} '
                  f'无人机={drones} 清单={path}', flush=True)
            return
        last_error = f'code={result.returncode}, missing={missing[:6]}, humans={len(humans)}, drones={drones}'
        time.sleep(.5)
    raise RuntimeError('ma52 运行时实体核验失败，拒绝启用控制: ' + last_error)


class Monitor(Node):
    def __init__(self):
        super().__init__(f'one_command_monitor_{os.getpid()}')
        self.status = None
        self.status_at = 0.0
        self.image_at = 0.0
        self.clock_at = 0.0
        self.clock_value = None
        self.clock_advancing = False
        self.create_subscription(String, control_topic(0, 'status'), self._status, STATUS_QOS)
        self.create_subscription(Image, '/drone_0/image', self._image, qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.actions = self.create_publisher(String, control_topic(0, 'action'), 10)

    def _status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_at = time.monotonic()
        except (TypeError, ValueError):
            pass

    def _image(self, msg):
        if msg.width == 640 and msg.height == 480 and len(msg.data):
            self.image_at = time.monotonic()

    def _on_clock(self, msg):
        value = msg.clock.sec * 1000000000 + msg.clock.nanosec
        if self.clock_value is not None and value > self.clock_value:
            self.clock_advancing = True
        self.clock_value = value
        self.clock_at = time.monotonic()

    def ready(self):
        now = time.monotonic()
        return bool(self.status and now - self.status_at < 1 and now - self.image_at < 1.5
                    and now - self.clock_at < 1.5 and self.clock_advancing
                    and self.status.get('origin_ready') and self.status.get('pose_fresh')
                    and not self.status.get('fatal_error') and not self.status.get('external_command_fault'))

    def land(self):
        event = {'action': 'land', 'event_id': 'run_manager:' + uuid.uuid4().hex}
        self.actions.publish(String(data=json.dumps(event)))


def run_all(args):
    if args.drones != 1:
        raise ValueError('一键模式目前仅支持单机')
    if args.detect and not args.weights.expanduser().is_file():
        raise ValueError(f'模型权重不存在: {args.weights}')
    interrupted = None
    children = {}
    node = None
    previous = {}
    unsafe = False

    def request_exit(signum, frame):
        nonlocal interrupted
        interrupted = signum
        print('收到退出请求：先撤销输入并确认受控降落。', flush=True)

    def start(name, command):
        print(f'[run] 启动 {name}: {command}', flush=True)
        p = subprocess.Popen([sys.executable, str(PROJECT_ROOT / 'main.py'), *command],
                             cwd=PROJECT_ROOT, start_new_session=True)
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

    try:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous[sig] = signal.signal(sig, request_exit)
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        node = Monitor()
        sim = start('simulation', ['simulate', '--scene', args.scene, '--drones', '1'])
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline and not interrupted:
            rclpy.spin_once(node, timeout_sec=.1)
            if sim.poll() is not None:
                raise RuntimeError('仿真或监督节点提前退出，未启用控制')
            if node.ready():
                break
        else:
            if not interrupted:
                raise RuntimeError('等待 /clock、机载图像和监督状态就绪超时')
        if interrupted:
            return 130
        print('[run] /clock、640×480 RGB、drone_0 位姿及监督节点已就绪。', flush=True)
        if args.scene == 'ma52':
            validate_ma52_entities(str(node.status['run_id']))
        keyboard = start('keyboard', ['keyboard', '--drone', '0'])
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not interrupted:
            rclpy.spin_once(node, timeout_sec=.1)
            if keyboard.poll() is not None or sim.poll() is not None:
                raise RuntimeError('键盘客户端或仿真提前退出')
            if node.status and node.status.get('keyboard_active') and node.ready():
                break
        else:
            if not interrupted:
                raise RuntimeError('键盘心跳没有生效')
        if interrupted:
            return 130
        cmd = ['capture', '--drone', '0', '--integrated-mouse']
        if args.detect:
            cmd += ['--detect', '--weights', str(args.weights), '--conf', str(args.conf),
                    '--imgsz', str(args.imgsz), '--device', args.device, '--detect-fps', str(args.detect_fps)]
        capture = start('capture', cmd)
        print('[run] 在相机窗口按 M 切换 Q/E 与鼠标右键偏航；先 L 降落再退出。', flush=True)
        while not interrupted:
            rclpy.spin_once(node, timeout_sec=.1)
            if capture.poll() is not None:
                print('[run] 相机窗口已关闭。', flush=True)
                break
            if sim.poll() is not None:
                print('[run] 错误：仿真/bridge/监督节点退出，无法确认降落。', file=sys.stderr, flush=True)
                unsafe = True
                break
            if keyboard.poll() is not None:
                print('[run] 错误：键盘客户端退出。', file=sys.stderr, flush=True)
                break
        stop('capture')  # GUI emits zero intent before leaving.
        # Keep the supervisor and keyboard heartbeat alive until a real landing is confirmed.
        last_request = 0.0
        warned = False
        while sim.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            status = node.status or {}
            fresh = time.monotonic() - node.status_at < 1.5
            if fresh and status.get('flight_state') == 'STOPPED' and not status.get('motors_enabled'):
                print('[run] 已确认 STOPPED、motors_enabled=false，开始清理。', flush=True)
                break
            if fresh and status.get('motors_enabled') and status.get('flight_state') != 'LANDING' and time.monotonic()-last_request > 4:
                if keyboard.poll() is not None:
                    keyboard = start('keyboard', ['keyboard', '--drone', '0'])
                node.land(); last_request = time.monotonic()
                print('[run] 空中退出：已请求受控降落，保留仿真与监督节点。', flush=True)
            if not warned and (time.monotonic()-last_request > 30 or not fresh):
                print('[run] 尚未确认安全着陆；保持仿真运行并继续等待，请检查状态。', file=sys.stderr, flush=True)
                warned = True
        if sim.poll() is not None:
            unsafe = True
        return 1 if unsafe else 0
    finally:
        # Never tear down a healthy simulation while a fresh status says airborne.
        status = node.status if node else None
        airborne = bool(status and (status.get('motors_enabled') or status.get('flight_state') not in {'STOPPED'}))
        if airborne and children.get('simulation') and children['simulation'].poll() is None:
            print('[run] 无法确认着陆，保留仿真和键盘进程以便恢复；请检查并手动降落。', file=sys.stderr, flush=True)
        else:
            for name in ('capture', 'keyboard', 'simulation'):
                stop(name)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, old in previous.items():
            signal.signal(sig, old)
