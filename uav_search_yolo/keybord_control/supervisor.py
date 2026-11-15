"""Single-owner flight supervisor for manual keyboard and mouse intentions."""

from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String

from .common import LOG_ROOT, control_topic, stamp_to_ns, utc_now, write_json_atomic
from .math3d import normalized_quaternion, pose_record, quaternion_to_euler, relative_pose


STATUS_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class FlightSupervisor(Node):
    """Arbitrate intent, own cmd_vel/enable, and keep the immutable run origin."""

    def __init__(
        self,
        drone: int,
        run_id: str,
        world_info: dict[str, Any],
        horizontal_speed: float = 0.25,
        vertical_speed: float = 0.15,
        yaw_rate: float = 0.30,
        command_timeout: float = 0.35,
        mode_timeout: float = 0.65,
        linear_acceleration: float = 0.60,
        yaw_acceleration: float = 0.90,
    ) -> None:
        super().__init__(f"manual_flight_supervisor_drone_{drone}_{os.getpid()}")
        self.drone = drone
        self.world_info = world_info
        self.run_id_base = run_id
        self.run_reset_count = 0
        self.run_id = run_id
        self.horizontal_speed = float(horizontal_speed)
        self.vertical_speed = float(vertical_speed)
        self.yaw_rate = float(yaw_rate)
        self.command_timeout = float(command_timeout)
        self.mode_timeout = float(mode_timeout)
        self.linear_acceleration = float(linear_acceleration)
        self.yaw_acceleration = float(yaw_acceleration)

        ns = f"/drone_{drone}"
        # Public final output remains inspectable at /drone_N/cmd_vel.  The Gazebo bridge
        # listens only to the private actuator topics, so archived test_drone cannot race it.
        self.command_publisher = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)
        self.enable_publisher = self.create_publisher(Bool, f"{ns}/enable", 10)
        self.actuator_command_publisher = self.create_publisher(
            Twist, control_topic(drone, "actuator/cmd_vel"), 10
        )
        self.actuator_enable_publisher = self.create_publisher(
            Bool, control_topic(drone, "actuator/enable"), 10
        )
        self.status_publisher = self.create_publisher(
            String, control_topic(drone, "status"), STATUS_QOS
        )
        self.run_info_publisher = self.create_publisher(
            String, control_topic(drone, "run_info"), STATUS_QOS
        )
        self.create_subscription(
            Odometry,
            f"/evaluation/drone_{drone}/ground_truth",
            self._on_odometry,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Bool, control_topic(drone, "keyboard_mode"), self._on_keyboard_mode, 10
        )
        self.create_subscription(
            Bool, control_topic(drone, "mouse_mode"), self._on_mouse_mode, 10
        )
        self.create_subscription(
            String, control_topic(drone, "input_intent"), self._on_input, 10
        )
        self.create_subscription(
            String, control_topic(drone, "action"), self._on_action, 10
        )
        self.timer = self.create_timer(0.05, self._tick)

        self.last_tick = time.monotonic()
        self.last_status_publish = 0.0
        self.last_run_publish = 0.0
        self.last_conflict_check = 0.0
        self.last_keyboard_heartbeat = -math.inf
        self.last_mouse_heartbeat = -math.inf
        self.last_input_at = -math.inf
        self.keyboard_requested = False
        self.mouse_requested = False
        self.keyboard_effective_previous = False
        self.mouse_effective_previous = False
        self.input_blocked_until = 0.0
        self.input_data = self._zero_input()
        self.input_source_id = ""
        self.last_input_sequence = -1
        self.seen_actions: deque[str] = deque(maxlen=128)
        self.hard_zero_requested = True

        self.flight_state = "STOPPED"
        self.motors_enabled = False
        self.takeoff_target_z: float | None = None
        self.landing_stable_since: float | None = None
        self.takeoff_stable_since: float | None = None
        self.current_command = np.zeros(4, dtype=float)

        self.pose_received_at = -math.inf
        self.current_position: np.ndarray | None = None
        self.current_quaternion: np.ndarray | None = None
        self.current_linear_velocity = np.zeros(3, dtype=float)
        self.last_pose_stamp_ns: int | None = None
        self.origin_position: np.ndarray | None = None
        self.origin_quaternion: np.ndarray | None = None
        self.origin_stamp_ns: int | None = None
        self.origin_warning: str | None = None
        self.stability_samples: deque[tuple[float, np.ndarray, np.ndarray, int]] = deque(maxlen=80)
        self.pose_frame_id = ""
        self.pose_child_frame_id = ""

        self.external_command_publishers: list[str] = []
        self.external_command_fault = False
        self.fatal_error: str | None = None
        self._open_run_logs("simulation_start")
        self._event("supervisor_started", limits=self._limits_record())
        self.get_logger().info(
            f"drone_{drone} 监督节点已启动；最终速度话题由本节点单独发布。"
        )

    @staticmethod
    def _zero_input() -> dict[str, Any]:
        return {
            "focus": False,
            "forward": 0.0,
            "left": 0.0,
            "vertical": 0.0,
            "keyboard_yaw": 0.0,
            "mouse_yaw": 0.0,
            "mouse_dragging": False,
            "sequence": -1,
        }

    def _limits_record(self) -> dict[str, float]:
        return {
            "horizontal_speed_mps": self.horizontal_speed,
            "vertical_speed_mps": self.vertical_speed,
            "yaw_rate_radps": self.yaw_rate,
            "linear_acceleration_mps2": self.linear_acceleration,
            "yaw_acceleration_radps2": self.yaw_acceleration,
            "command_timeout_wall_seconds": self.command_timeout,
            "mode_timeout_wall_seconds": self.mode_timeout,
            "publish_rate_hz": 20.0,
        }

    def _open_run_logs(self, reason: str) -> None:
        run_dir = LOG_ROOT / "runs" / self.run_id / f"drone_{self.drone}"
        run_dir.mkdir(parents=True, exist_ok=False)
        self.run_dir = run_dir
        self.pose_log_path = run_dir / "pose.jsonl"
        self.event_log_path = run_dir / "events.jsonl"
        self.pose_log = self.pose_log_path.open("a", encoding="utf-8", buffering=1)
        self.event_log = self.event_log_path.open("a", encoding="utf-8", buffering=1)
        self.event_log.write(
            json.dumps(
                {"event": "run_opened", "reason": reason, "run_id": self.run_id, "utc": utc_now()},
                ensure_ascii=False,
            )
            + "\n"
        )

    def _event(self, event: str, **fields: Any) -> None:
        record = {"event": event, "utc": utc_now(), "wall_monotonic": time.monotonic()}
        record.update(fields)
        self.event_log.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")

    def _on_keyboard_mode(self, message: Bool) -> None:
        now = time.monotonic()
        if message.data:
            self.keyboard_requested = True
            self.last_keyboard_heartbeat = now
        else:
            self.keyboard_requested = False
            self.last_keyboard_heartbeat = -math.inf
            self._clear_intent("keyboard_mode_disabled")

    def _on_mouse_mode(self, message: Bool) -> None:
        now = time.monotonic()
        if message.data:
            self.mouse_requested = True
            self.last_mouse_heartbeat = now
        else:
            self.mouse_requested = False
            self.last_mouse_heartbeat = -math.inf
            self._clear_intent("mouse_mode_disabled")

    @staticmethod
    def _finite_clamped(value: Any, low: float = -1.0, high: float = 1.0) -> float:
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("non-finite intent")
        return min(high, max(low, number))

    def _on_input(self, message: String) -> None:
        try:
            value = json.loads(message.data)
            source_id = str(value.get("source_id", ""))
            if not source_id:
                raise ValueError("missing source_id")
            if source_id != self.input_source_id:
                self.input_source_id = source_id
                self.last_input_sequence = -1
                self._clear_intent("input_source_changed")
            sequence = int(value.get("sequence", -1))
            if sequence < self.last_input_sequence:
                return
            parsed = {
                "focus": bool(value.get("focus", False)),
                "forward": self._finite_clamped(value.get("forward", 0.0)),
                "left": self._finite_clamped(value.get("left", 0.0)),
                "vertical": self._finite_clamped(value.get("vertical", 0.0)),
                "keyboard_yaw": self._finite_clamped(value.get("keyboard_yaw", 0.0)),
                "mouse_yaw": self._finite_clamped(
                    value.get("mouse_yaw", 0.0), -self.yaw_rate, self.yaw_rate
                ),
                "mouse_dragging": bool(value.get("mouse_dragging", False)),
                "sequence": sequence,
            }
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"忽略无效输入意图: {exc}")
            return
        self.last_input_sequence = sequence
        self.last_input_at = time.monotonic()
        if not parsed["focus"]:
            self.input_data = self._zero_input()
            self.hard_zero_requested = True
        elif self.last_input_at < self.input_blocked_until:
            self.input_data = self._zero_input()
        else:
            self.input_data = parsed

    def _on_action(self, message: String) -> None:
        try:
            value = json.loads(message.data)
            action = str(value["action"]).lower()
            event_id = str(value["event_id"])
        except (KeyError, TypeError, json.JSONDecodeError):
            self.get_logger().warning("忽略格式错误的动作消息")
            return
        if event_id in self.seen_actions:
            return
        self.seen_actions.append(event_id)
        now = time.monotonic()
        keyboard_active = self.keyboard_requested and now - self.last_keyboard_heartbeat <= self.mode_timeout
        if action == "stop":
            self._clear_intent("operator_stop")
            if self.flight_state in {"TAKING_OFF", "LANDING"}:
                interrupted = self.flight_state.lower()
                self.flight_state = "FLYING"
                self._event(f"{interrupted}_interrupted_by_stop")
            return
        if not keyboard_active:
            self._event("action_rejected", action=action, reason="keyboard_mode_inactive")
            return
        if action == "takeoff":
            # Refresh graph ownership synchronously so a new competing publisher cannot race T.
            self._check_command_owners()
            if self.external_command_fault:
                self._event("action_rejected", action=action, reason="external_cmd_vel_publisher")
            elif not (
                self.input_data["focus"]
                and now - self.last_input_at <= self.command_timeout
                and now >= self.input_blocked_until
            ):
                self._event("action_rejected", action=action, reason="focused_input_not_fresh")
            elif self.origin_position is None or not self._pose_fresh(now):
                self._event("action_rejected", action=action, reason="origin_or_pose_not_ready")
            elif self.flight_state != "STOPPED":
                self._event("action_rejected", action=action, reason="already_airborne_or_busy")
            else:
                self.takeoff_target_z = float(self.origin_position[2] + 1.0)
                self.motors_enabled = True
                self.flight_state = "TAKING_OFF"
                self.takeoff_stable_since = None
                self._event("takeoff_started", target_world_z_m=self.takeoff_target_z)
        elif action == "land":
            if self.external_command_fault:
                self._event("action_rejected", action=action, reason="external_cmd_vel_publisher")
            elif not self.motors_enabled or self.flight_state == "STOPPED":
                self._event("action_rejected", action=action, reason="motors_not_enabled")
            elif self.origin_position is None or not self._pose_fresh(now):
                self._event("action_rejected", action=action, reason="pose_not_ready")
            else:
                self.flight_state = "LANDING"
                self.landing_stable_since = None
                self._clear_intent("landing_started", preserve_flight_state=True)
                self._event("landing_started", target_world_z_m=float(self.origin_position[2]))
        else:
            self._event("action_rejected", action=action, reason="unknown_action")

    def _on_odometry(self, message: Odometry) -> None:
        stamp_ns = stamp_to_ns(message.header.stamp)
        if self.last_pose_stamp_ns is not None and stamp_ns + 100_000_000 < self.last_pose_stamp_ns:
            self._reset_for_clock_rewind(stamp_ns)
        self.last_pose_stamp_ns = stamp_ns
        position = np.array(
            (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            ),
            dtype=float,
        )
        try:
            quaternion = normalized_quaternion(
                (
                    message.pose.pose.orientation.x,
                    message.pose.pose.orientation.y,
                    message.pose.pose.orientation.z,
                    message.pose.pose.orientation.w,
                )
            )
        except ValueError as exc:
            self.get_logger().warning(f"忽略无效真值姿态: {exc}")
            return
        if not np.all(np.isfinite(position)):
            self.get_logger().warning("忽略含非有限位置的真值消息")
            return
        now = time.monotonic()
        self.pose_received_at = now
        self.current_position = position
        self.current_quaternion = quaternion
        self.current_linear_velocity = np.array(
            (
                message.twist.twist.linear.x,
                message.twist.twist.linear.y,
                message.twist.twist.linear.z,
            ),
            dtype=float,
        )
        self.pose_frame_id = message.header.frame_id
        self.pose_child_frame_id = message.child_frame_id
        if self.origin_position is None and self.flight_state == "STOPPED":
            self._consider_origin(now, position, quaternion, stamp_ns)
        self._write_pose_record(stamp_ns, position, quaternion, message)

    def _consider_origin(
        self, now: float, position: np.ndarray, quaternion: np.ndarray, stamp_ns: int
    ) -> None:
        self.stability_samples.append((now, position.copy(), quaternion.copy(), stamp_ns))
        while self.stability_samples and now - self.stability_samples[0][0] > 1.2:
            self.stability_samples.popleft()
        if len(self.stability_samples) < 12:
            return
        if now - self.stability_samples[0][0] < 0.75:
            return
        positions = np.stack([sample[1] for sample in self.stability_samples])
        if float(np.max(np.ptp(positions, axis=0))) > 0.015:
            return
        reference = self.stability_samples[-1][2]
        if min(abs(float(np.dot(reference, sample[2]))) for sample in self.stability_samples) < 0.9995:
            return
        _, position, quaternion, stamp_ns = self.stability_samples[-1]
        self.origin_position = position.copy()
        self.origin_quaternion = quaternion.copy()
        self.origin_stamp_ns = stamp_ns
        roll, pitch, _ = quaternion_to_euler(quaternion)
        if max(abs(roll), abs(pitch)) > math.radians(5.0):
            self.origin_warning = (
                f"初始 roll/pitch 较大 ({math.degrees(roll):.2f}°, {math.degrees(pitch):.2f}°)；"
                "start_frame 的 Z 不可视为严格重力竖直。"
            )
            self.get_logger().warning(self.origin_warning)
        self._publish_origin()
        self._event("origin_fixed", origin=self._origin_record())
        self.get_logger().info("起飞前稳定真值已固定为本次 start_frame；相对位姿现在可用。")

    def _origin_record(self) -> dict[str, Any] | None:
        if self.origin_position is None or self.origin_quaternion is None:
            return None
        return {
            "stamp_ns": self.origin_stamp_ns,
            "world_body_pose": pose_record(self.origin_position, self.origin_quaternion),
            "warning": self.origin_warning,
        }

    def _run_info(self) -> dict[str, Any]:
        return {
            "run_id": self.run_id,
            "drone_id": self.drone,
            "mode": "manual_collection",
            "pose_source": "gazebo_ground_truth",
            "world": self.world_info,
            "start_frame": "start_frame",
            "origin": self._origin_record(),
            "pose_log": str(self.pose_log_path),
            "odometry_topic": f"/evaluation/drone_{self.drone}/ground_truth",
            "odometry_frame_id": self.pose_frame_id,
            "odometry_child_frame_id": self.pose_child_frame_id,
            "body_reference_note": (
                "Gazebo OdometryPublisher uses the model frame named drone_N; base_link has identity pose "
                "inside the model, so the two frames are coincident in this SDF."
            ),
            "quaternion_order": "x,y,z,w",
            "euler_convention": "R = Rz(yaw) Ry(pitch) Rx(roll); rx=roll, ry=pitch, rz=yaw",
            "angle_unit": "radian",
            "position_unit": "meter",
            "limits": self._limits_record(),
            "final_command_topic": f"/drone_{self.drone}/cmd_vel",
            "private_actuator_command_topic": control_topic(
                self.drone, "actuator/cmd_vel"
            ),
            "private_actuator_enable_topic": control_topic(
                self.drone, "actuator/enable"
            ),
        }

    def _publish_origin(self) -> None:
        info = self._run_info()
        write_json_atomic(self.run_dir / "run_info.json", info)
        write_json_atomic(LOG_ROOT / f"latest_run_drone_{self.drone}.json", info)
        self.run_info_publisher.publish(String(data=json.dumps(info, ensure_ascii=False)))
        self.last_run_publish = time.monotonic()

    def _write_pose_record(
        self, stamp_ns: int, position: np.ndarray, quaternion: np.ndarray, message: Odometry
    ) -> None:
        relative = None
        if self.origin_position is not None and self.origin_quaternion is not None:
            relative_position, relative_quaternion = relative_pose(
                self.origin_position, self.origin_quaternion, position, quaternion
            )
            relative = pose_record(relative_position, relative_quaternion)
        record = {
            "run_id": self.run_id,
            "drone_id": self.drone,
            "pose_source": "gazebo_ground_truth",
            "mode": "manual_collection",
            "stamp_ns": stamp_ns,
            "received_utc": utc_now(),
            "frame_id": message.header.frame_id,
            "child_frame_id": message.child_frame_id,
            "world_body_pose": pose_record(position, quaternion),
            "relative_start_body_pose": relative,
            "linear_velocity_reported": {
                "x": message.twist.twist.linear.x,
                "y": message.twist.twist.linear.y,
                "z": message.twist.twist.linear.z,
            },
        }
        self.pose_log.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")

    def _reset_for_clock_rewind(self, new_stamp_ns: int) -> None:
        self._event("clock_rewind_detected", new_stamp_ns=new_stamp_ns, previous_stamp_ns=self.last_pose_stamp_ns)
        self._clear_intent("clock_rewind")
        self.fatal_error = (
            "检测到仿真时钟回退；当前实例停止，必须重新运行 simulate 以创建新的 run 和起点"
        )
        self.get_logger().error(self.fatal_error)

    def _pose_fresh(self, now: float) -> bool:
        return self.current_position is not None and now - self.pose_received_at <= 0.5

    def _clear_intent(self, reason: str, preserve_flight_state: bool = False) -> None:
        self.input_data = self._zero_input()
        self.last_input_at = -math.inf
        self.hard_zero_requested = True
        self.input_blocked_until = time.monotonic() + 0.12
        if not preserve_flight_state and self.flight_state == "TAKING_OFF":
            self.flight_state = "FLYING"
        if hasattr(self, "event_log"):
            self._event("intent_cleared", reason=reason)

    @staticmethod
    def _slew(current: float, target: float, amount: float) -> float:
        if target > current:
            return min(target, current + amount)
        return max(target, current - amount)

    def _desired_command(
        self, now: float, keyboard_active: bool, mouse_active: bool
    ) -> tuple[np.ndarray, bool]:
        desired = np.zeros(4, dtype=float)
        hard_zero = self.hard_zero_requested
        if self.external_command_fault or self.fatal_error:
            return desired, True
        input_fresh = (
            keyboard_active
            and self.input_data["focus"]
            and now - self.last_input_at <= self.command_timeout
            and now >= self.input_blocked_until
        )
        pose_fresh = self._pose_fresh(now)
        if self.flight_state == "TAKING_OFF":
            if not input_fresh:
                self.flight_state = "FLYING"
                self._event("takeoff_interrupted", reason="operator_input_not_fresh")
                return desired, True
            if pose_fresh and self.takeoff_target_z is not None and self.current_position is not None:
                error = self.takeoff_target_z - float(self.current_position[2])
                desired[2] = min(self.vertical_speed, max(-self.vertical_speed, 0.8 * error))
                if abs(error) < 0.06 and abs(float(self.current_linear_velocity[2])) < 0.08:
                    self.takeoff_stable_since = self.takeoff_stable_since or now
                    if now - self.takeoff_stable_since >= 0.5:
                        self.flight_state = "FLYING"
                        desired[2] = 0.0
                        self._event("takeoff_completed", world_z_m=float(self.current_position[2]))
                else:
                    self.takeoff_stable_since = None
            else:
                return desired, True
        elif self.flight_state == "LANDING":
            if pose_fresh and self.origin_position is not None and self.current_position is not None:
                # A focus-loss zero is for manual motion.  Once LANDING has been
                # accepted, keep the supervised descent active even if the window
                # loses focus or the capture process exits.
                hard_zero = False
                error = float(self.origin_position[2] - self.current_position[2])
                desired[2] = min(self.vertical_speed, max(-self.vertical_speed, 0.8 * error))
                relative_height = float(self.current_position[2] - self.origin_position[2])
                if relative_height <= 0.08 and abs(float(self.current_linear_velocity[2])) < 0.08:
                    self.landing_stable_since = self.landing_stable_since or now
                    if now - self.landing_stable_since >= 0.7:
                        self.flight_state = "STOPPED"
                        self.motors_enabled = False
                        desired[:] = 0.0
                        self._event("landing_completed", relative_height_m=relative_height)
                else:
                    self.landing_stable_since = None
            else:
                return desired, True
        elif self.flight_state == "FLYING" and input_fresh:
            forward = float(self.input_data["forward"])
            left = float(self.input_data["left"])
            magnitude = math.hypot(forward, left)
            if magnitude > 1.0:
                forward /= magnitude
                left /= magnitude
            desired[0] = forward * self.horizontal_speed
            desired[1] = left * self.horizontal_speed
            desired[2] = float(self.input_data["vertical"]) * self.vertical_speed
            if mouse_active:
                if self.input_data["mouse_dragging"]:
                    desired[3] = float(self.input_data["mouse_yaw"])
                else:
                    self.current_command[3] = 0.0
            else:
                desired[3] = float(self.input_data["keyboard_yaw"]) * self.yaw_rate
            hard_zero = False
        elif self.flight_state in {"STOPPED", "FLYING"}:
            hard_zero = True
        return desired, hard_zero

    def _tick(self) -> None:
        now = time.monotonic()
        dt = min(0.15, max(0.001, now - self.last_tick))
        self.last_tick = now
        keyboard_active = self.keyboard_requested and now - self.last_keyboard_heartbeat <= self.mode_timeout
        mouse_heartbeat = self.mouse_requested and now - self.last_mouse_heartbeat <= self.mode_timeout
        mouse_active = keyboard_active and mouse_heartbeat
        if now - self.last_conflict_check >= 0.10:
            self._check_command_owners()
            self.last_conflict_check = now
        if keyboard_active != self.keyboard_effective_previous or mouse_active != self.mouse_effective_previous:
            self._clear_intent("mode_transition")
            self.keyboard_effective_previous = keyboard_active
            self.mouse_effective_previous = mouse_active
        desired, hard_zero = self._desired_command(now, keyboard_active, mouse_active)
        if hard_zero:
            self.current_command[:] = 0.0
        else:
            for index in range(3):
                self.current_command[index] = self._slew(
                    float(self.current_command[index]),
                    float(desired[index]),
                    self.linear_acceleration * dt,
                )
            self.current_command[3] = self._slew(
                float(self.current_command[3]),
                float(desired[3]),
                self.yaw_acceleration * dt,
            )
        horizontal_norm = float(np.linalg.norm(self.current_command[:2]))
        if horizontal_norm > self.horizontal_speed:
            self.current_command[:2] *= self.horizontal_speed / horizontal_norm
        self.current_command[2] = min(
            self.vertical_speed, max(-self.vertical_speed, self.current_command[2])
        )
        self.current_command[3] = min(self.yaw_rate, max(-self.yaw_rate, self.current_command[3]))
        command = Twist()
        command.linear.x = float(self.current_command[0])
        command.linear.y = float(self.current_command[1])
        command.linear.z = float(self.current_command[2])
        command.angular.z = float(self.current_command[3])
        self.command_publisher.publish(command)
        self.actuator_command_publisher.publish(command)
        enable_message = Bool(data=self.motors_enabled)
        self.enable_publisher.publish(enable_message)
        self.actuator_enable_publisher.publish(enable_message)
        self.hard_zero_requested = False
        self._publish_status(now, keyboard_active, mouse_active)
        if self.origin_position is not None and now - self.last_run_publish >= 1.0:
            self.run_info_publisher.publish(String(data=json.dumps(self._run_info(), ensure_ascii=False)))
            self.last_run_publish = now

    def _check_command_owners(self) -> None:
        topic = f"/drone_{self.drone}/cmd_vel"
        own_name = self.get_name()
        external = sorted(
            f"{info.node_namespace.rstrip('/')}/{info.node_name}"
            for info in self.get_publishers_info_by_topic(topic)
            if info.node_name != own_name
        )
        if external != self.external_command_publishers:
            self.external_command_publishers = external
            if external:
                self.external_command_fault = True
                self._clear_intent("external_cmd_vel_publisher")
                self.get_logger().error(
                    f"检测到其他 {topic} 发布者，禁止与 test_drone 等并行控制: {external}"
                )
                self._event("cmd_vel_publisher_conflict", external_publishers=external)
            elif self.external_command_fault:
                self.external_command_fault = False
                self._event("cmd_vel_publisher_conflict_cleared")
                self.get_logger().info("其他 cmd_vel 发布者已消失；控制互锁已解除。")

    def _control_mode(self, keyboard_active: bool, mouse_active: bool) -> str:
        if self.external_command_fault:
            return "CONTROL_CONFLICT"
        if self.fatal_error:
            return "SIMULATION_FAULT"
        if self.flight_state == "STOPPED":
            return "STOPPED"
        if self.flight_state == "TAKING_OFF":
            return "TAKING_OFF"
        if self.flight_state == "LANDING":
            return "LANDING"
        if not keyboard_active or time.monotonic() - self.last_input_at > self.command_timeout:
            return "VELOCITY_HOLD"
        return "MOUSE_YAW" if mouse_active else "KEYBOARD"

    def _publish_status(self, now: float, keyboard_active: bool, mouse_active: bool) -> None:
        position = None
        if self.current_position is not None:
            position = {
                "x": float(self.current_position[0]),
                "y": float(self.current_position[1]),
                "z": float(self.current_position[2]),
            }
        status = {
            "run_id": self.run_id,
            "drone_id": self.drone,
            "flight_state": self.flight_state,
            "control_mode": self._control_mode(keyboard_active, mouse_active),
            "keyboard_active": keyboard_active,
            "mouse_yaw_active": mouse_active,
            "origin_ready": self.origin_position is not None,
            "pose_fresh": self._pose_fresh(now),
            "motors_enabled": self.motors_enabled,
            "world_position_m": position,
            "command_body_frame": {
                "forward_x_mps": float(self.current_command[0]),
                "left_y_mps": float(self.current_command[1]),
                "up_z_mps": float(self.current_command[2]),
                "yaw_z_radps": float(self.current_command[3]),
            },
            "external_cmd_vel_publishers": self.external_command_publishers,
            "external_command_fault": self.external_command_fault,
            "fatal_error": self.fatal_error,
            "status_utc": utc_now(),
        }
        self.status_publisher.publish(String(data=json.dumps(status, ensure_ascii=False)))
        self.last_status_publish = now

    def prepare_shutdown(self) -> dict[str, Any]:
        """Publish a final zero; never cut motors while the aircraft is airborne."""
        self.current_command[:] = 0.0
        for _ in range(4):
            zero = Twist()
            self.command_publisher.publish(zero)
            self.actuator_command_publisher.publish(zero)
            if self.flight_state == "STOPPED":
                disabled = Bool(data=False)
                self.enable_publisher.publish(disabled)
                self.actuator_enable_publisher.publish(disabled)
            time.sleep(0.03)
        airborne = self.flight_state != "STOPPED" and self.motors_enabled
        self._event(
            "simulation_process_shutdown",
            airborne=airborne,
            result="simulation_terminated" if airborne else "landed_or_stopped",
        )
        self.pose_log.close()
        self.event_log.close()
        return {"drone": self.drone, "airborne": airborne, "flight_state": self.flight_state}

