"""Fly one PX4 drone by keyboard from its camera, for the manual search baseline.

    python3 manual_pilot.py --out mission_runs/baselines/<run>

T take off, L land. W S forward and back, A D left and right, R F up and down, Q E turn left and right. Space stops
(holds position). Releasing every key also stops. Clicking away from the window stops the drone too.

C: "I can see a target". manual_baseline.py checks the press against what was really in the camera's view and the
window shows the answer (found, already found, or no target there). Every press is recorded.

The window shows only the drone's camera: no map, no layout, no targets. The status line comes from
manual_baseline.py: time since take-off and how many targets are found.

Control is PX4 offboard velocity, as drone_flight sends it: setpoints at 20 Hz in PX4's NED frame, built from the
keys relative to the drone's heading. There is no obstacle avoidance, which is the point of a manual baseline. Run
drone_flight beside this and the two would fight over the offboard setpoints, so run_manual_baseline.py does not
start it.

Every key press and release is written to <out>/inputs.jsonl with simulation and wall time.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import threading
import time

DRONE_ID = 1
TAKEOFF_ALTITUDE_M = 1.15      # room_mission.SEARCH_ALTITUDE_M: the autonomous drones search at this height
MIN_ALTITUDE_M = 0.5           # R F stop at these heights; L lands
MAX_ALTITUDE_M = 2.0           # the generator's rooms are 2.5 m high
SPEED_MPS = 0.5                # explore_runner.SEARCH_SPEED_MPS: the cap the autonomous search flies under
VERTICAL_MPS = 0.3
YAW_RATE = 0.6                 # rad/s
CLIMB_MPS = 1.0                # drone_flight's take-off climb
CLAIM_SHOWN_S = 3.0            # how long the answer to a C press stays on screen (real seconds)
KEYS = {'w': (1, 0, 0, 0), 's': (-1, 0, 0, 0), 'a': (0, -1, 0, 0), 'd': (0, 1, 0, 0),
        'r': (0, 0, 1, 0), 'f': (0, 0, -1, 0), 'q': (0, 0, 0, 1), 'e': (0, 0, 0, -1)}


def yaw_ned(q) -> float:
    """Heading from a PX4 quaternion [w, x, y, z] (FRD body to NED): 0 north, positive turning east."""
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def command(held, heading: float, altitude: float | None, speed: float = SPEED_MPS, vertical: float = VERTICAL_MPS,
            yaw_rate: float = YAW_RATE) -> tuple[float, float, float, float]:
    """The keys held, as a PX4 NED velocity (north, east, down) and yaw speed (positive turns east, clockwise).

    Forward and right are along the drone's heading. Diagonals are no faster than straight lines. Climbing stops at
    MAX_ALTITUDE_M and descending at MIN_ALTITUDE_M.
    """
    forward = sum(KEYS[k][0] for k in held if k in KEYS)
    right = sum(KEYS[k][1] for k in held if k in KEYS)
    up = sum(KEYS[k][2] for k in held if k in KEYS)
    left_turn = sum(KEYS[k][3] for k in held if k in KEYS)
    norm = math.hypot(forward, right)
    if norm > 1.0:
        forward, right = forward / norm, right / norm
    c, s = math.cos(heading), math.sin(heading)
    north = speed * (c * forward - s * right)
    east = speed * (s * forward + c * right)
    if altitude is not None and ((up > 0 and altitude >= MAX_ALTITUDE_M) or (up < 0 and altitude <= MIN_ALTITUDE_M)):
        up = 0
    return north, east, -vertical * up, -yaw_rate * left_turn


class Pilot:
    """The drone's state and the operator's commands; owned by the ROS thread, read by the window."""

    def __init__(self):
        self.lock = threading.Lock()
        self.held: set[str] = set()
        self.heading = None
        self.altitude = None
        self.nav_state = self.arming_state = None
        self.phase = 'ground'             # ground -> takeoff -> flying -> landing
        self.ticks = 0
        self.image = None                 # (width, height, rgb bytes)
        self.status = {}
        self.message = 'Waiting for PX4'
        self.clock = []                   # (wall, sim) samples: how fast the simulation runs


def sim_speed(samples) -> float | None:
    """Simulation seconds per real second over the samples [(wall, sim)], or None if too few."""
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < 1.0:
        return None
    (w0, s0), (w1, s1) = samples[0], samples[-1]
    return (s1 - s0) / (w1 - w0)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', type=Path, required=True, help='run folder: inputs.jsonl is written here')
    parser.add_argument('--speed', type=float, default=SPEED_MPS, help='horizontal speed, m/s')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import (qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                           QoSReliabilityPolicy)
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleOdometry, VehicleStatus
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtGui import QColor, QFont, QImage, QPainter
    from PyQt5.QtWidgets import QApplication, QWidget

    args.out.mkdir(parents=True, exist_ok=True)
    inputs = (args.out / 'inputs.jsonl').open('a')
    pilot = Pilot()
    status_suffix = f'_v{VehicleStatus.MESSAGE_VERSION}' if getattr(VehicleStatus, 'MESSAGE_VERSION', 0) else ''
    cmd_suffix = f'_v{VehicleCommand.MESSAGE_VERSION}' if getattr(VehicleCommand, 'MESSAGE_VERSION', 0) else ''
    px4 = f'/drone{DRONE_ID}/fmu'
    offboard_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    shown = {'n': 0, 'until': 0.0, 'text': '', 'result': ''}     # the answer to the last C press, while it shows

    rclpy.init()
    node = Node('manual_pilot', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    px4_qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)     # as drone_flight
    offboard_pub = node.create_publisher(OffboardControlMode, f'{px4}/in/offboard_control_mode', px4_qos)
    setpoint_pub = node.create_publisher(TrajectorySetpoint, f'{px4}/in/trajectory_setpoint', px4_qos)
    command_pub = node.create_publisher(VehicleCommand, f'{px4}/in/vehicle_command{cmd_suffix}', px4_qos)
    claim_pub = node.create_publisher(String, '/manual_baseline/claim', 10)

    def usec() -> int:
        return int(node.get_clock().now().nanoseconds / 1000)

    def vehicle_command(cmd, p1=0.0, p2=0.0):
        msg = VehicleCommand(timestamp=usec(), command=cmd, param1=float(p1), param2=float(p2),
                             target_system=DRONE_ID, target_component=1, source_system=1, source_component=1,
                             from_external=True)
        command_pub.publish(msg)

    def log(event, key=None):
        entry = {'sim_t': round(node.get_clock().now().nanoseconds * 1e-9, 3), 'wall': round(time.time(), 3),
                 'event': event}
        if key:
            entry['key'] = key
        inputs.write(json.dumps(entry) + '\n')
        inputs.flush()

    def on_status(msg):
        with pilot.lock:
            pilot.nav_state, pilot.arming_state = msg.nav_state, msg.arming_state

    def on_odometry(msg):
        with pilot.lock:
            if all(math.isfinite(float(v)) for v in msg.q):
                pilot.heading = yaw_ned(msg.q)
            if math.isfinite(float(msg.position[2])):
                pilot.altitude = -float(msg.position[2])

    def on_image(msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        data = bytes(msg.data)
        if msg.encoding == 'bgr8':
            import numpy as np
            frame = np.frombuffer(data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            data = np.ascontiguousarray(frame.reshape(msg.height, msg.width, 3)[:, :, ::-1]).tobytes()
        elif msg.step != msg.width * 3:
            data = b''.join(data[r * msg.step:r * msg.step + msg.width * 3] for r in range(msg.height))
        with pilot.lock:
            pilot.image = (msg.width, msg.height, data)

    def on_baseline(msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        claim = status.get('claim') or {}
        with pilot.lock:
            pilot.status = status
            if claim.get('n', 0) > shown['n']:
                shown.update(n=claim['n'], until=time.monotonic() + CLAIM_SHOWN_S, text=claim.get('text', ''),
                             result=claim.get('result', ''))

    def control():
        """20 Hz: keep offboard alive and send the velocity the keys ask for (drone_flight's pattern)."""
        with pilot.lock:
            phase, held, heading, altitude = pilot.phase, set(pilot.held), pilot.heading, pilot.altitude
            nav, armed = pilot.nav_state, pilot.arming_state == VehicleStatus.ARMING_STATE_ARMED
            pilot.ticks += 1
            ticks = pilot.ticks
            wall = time.time()
            pilot.clock = [c for c in pilot.clock if wall - c[0] <= 10.0] + [(wall, node.get_clock().now().nanoseconds * 1e-9)]
        if phase == 'landing':            # PX4 lands by itself; offboard setpoints resume after T
            if not armed and altitude is not None and altitude < 0.3:
                with pilot.lock:
                    pilot.phase, pilot.message = 'ground', 'Landed. T takes off again.'
            return
        offboard_pub.publish(OffboardControlMode(timestamp=usec(), position=False, velocity=True, acceleration=False,
                                                 attitude=False, body_rate=False))
        north = east = down = yawspeed = 0.0
        if phase == 'takeoff':
            down = -CLIMB_MPS
            if ticks >= 10 and ticks % 15 == 0:
                if nav != offboard_state:
                    vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                if not armed:
                    vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            if altitude is not None and altitude >= TAKEOFF_ALTITUDE_M - 0.05 and nav == offboard_state:
                with pilot.lock:
                    pilot.phase, pilot.message = 'flying', 'Flying'
                log('airborne')
                down = 0.0
        elif phase == 'flying' and heading is not None:
            north, east, down, yawspeed = command(held, heading, altitude, speed=args.speed)
        setpoint_pub.publish(TrajectorySetpoint(timestamp=usec(), position=[math.nan] * 3, acceleration=[math.nan] * 3,
                                                velocity=[float(north), float(east), float(down)], yaw=math.nan,
                                                yawspeed=float(yawspeed)))

    node.create_subscription(VehicleStatus, f'{px4}/out/vehicle_status{status_suffix}', on_status, px4_qos)
    node.create_subscription(VehicleOdometry, f'{px4}/out/vehicle_odometry', on_odometry, px4_qos)
    node.create_subscription(Image, f'/drone_{DRONE_ID}/image', on_image, qos_profile_sensor_data)
    node.create_subscription(String, '/manual_baseline/status', on_baseline, 10)
    node.create_timer(0.05, control)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    letters = {getattr(Qt, f'Key_{k.upper()}'): k for k in KEYS}

    class Window(QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle('Manual baseline: drone 1')
            self.setFocusPolicy(Qt.StrongFocus)
            self.resize(960, 760)

        def set_held(self, held, why=None):
            with pilot.lock:
                pilot.held = held
            if why:
                log(why)

        def keyPressEvent(self, event):
            if event.isAutoRepeat():
                return
            key = event.key()
            if key in letters:
                with pilot.lock:
                    pilot.held.add(letters[key])
                log('press', letters[key])
            elif key == Qt.Key_Space:
                self.set_held(set(), 'stop')
            elif key == Qt.Key_T:
                with pilot.lock:
                    if pilot.phase == 'ground':
                        pilot.phase, pilot.ticks, pilot.message = 'takeoff', 0, 'Taking off'
                log('takeoff')
            elif key == Qt.Key_C:
                claim_pub.publish(String(data=json.dumps({'t': node.get_clock().now().nanoseconds * 1e-9})))
                log('claim')
            elif key == Qt.Key_L:
                with pilot.lock:
                    pilot.phase, pilot.held, pilot.message = 'landing', set(), 'Landing'
                vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                log('land')

        def keyReleaseEvent(self, event):
            if not event.isAutoRepeat() and event.key() in letters:
                with pilot.lock:
                    pilot.held.discard(letters[event.key()])
                log('release', letters[event.key()])

        def focusOutEvent(self, event):
            self.set_held(set(), 'focus lost: stop')
            super().focusOutEvent(event)

        def paintEvent(self, _event):
            with pilot.lock:
                image, status = pilot.image, dict(pilot.status)
                phase, altitude, message, held = pilot.phase, pilot.altitude, pilot.message, sorted(pilot.held)
                speed = sim_speed(pilot.clock)
            p = QPainter(self)
            p.fillRect(self.rect(), QColor('#14161c'))
            cam_w = self.width()
            if image:
                w, h, data = image
                frame = QImage(data, w, h, w * 3, QImage.Format_RGB888)
                scaled = frame.scaled(cam_w, self.height() - 70, Qt.KeepAspectRatio, Qt.FastTransformation)
                p.drawImage((cam_w - scaled.width()) // 2, 40, scaled)
            p.setPen(QColor('#f4f4f4'))
            p.setFont(QFont('Sans', 12))
            t = status.get('t')
            clock = f'{int(t // 60)}:{int(t % 60):02d}' if t is not None else '--:--'
            found = f'{status.get("found", 0)} of {status.get("total", "?")} targets found'
            alt = f'{altitude:.2f} m' if altitude is not None else '-'
            if phase == 'takeoff':
                state = f'TAKING OFF: {alt} of {TAKEOFF_ALTITUDE_M:.2f} m'
            elif phase == 'ground':
                state = f'{message}   press T to take off'
            else:
                state = f'height {alt}   {phase}'
            outcome = status.get('outcome')
            line = f'{clock}   {found}   {state}'
            if outcome == 'all found':
                line += '   ALL FOUND: press L to land'
            elif outcome:
                line += f'   RUN OVER: {status.get("crash") or outcome}'
            p.drawText(12, 26, line)
            if time.monotonic() < shown['until']:
                colour = {'found': '#3ecf6e', 'false': '#ff6b5e'}.get(shown['result'], '#f0c94a')
                p.setFont(QFont('Sans', 20, QFont.Bold))
                p.setPen(QColor(colour))
                p.drawText(self.rect().adjusted(0, 60, 0, 0), Qt.AlignHCenter | Qt.AlignTop, shown['text'])
            p.setFont(QFont('Sans', 9))
            p.setPen(QColor('#8d93a3'))
            if speed is not None:
                p.drawText(12, self.height() - 28, f'Simulation running at {speed:.2f}x real time: '
                           'the drone moves that much slower than the keys suggest')
            p.drawText(12, self.height() - 10, 'T take off  L land  W/S A/D move  R/F up/down  Q/E turn  Space stop  C target seen'
                       + (f'   held: {" ".join(held)}' if held else ''))
            p.end()

    app = QApplication([])
    window = Window()
    window.show()
    redraw = QTimer()
    redraw.timeout.connect(window.update)
    redraw.start(100)                    # 10 Hz is plenty; the camera itself runs slower in simulation
    log('window open')
    try:
        app.exec_()
    finally:
        log('window closed')
        inputs.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
