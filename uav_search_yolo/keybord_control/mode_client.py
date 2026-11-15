"""Heartbeat-only keyboard and mouse mode clients; they never publish cmd_vel."""

from __future__ import annotations

import fcntl
import json
import os
import signal
import sys
import time
from typing import Any

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String

from .common import LOG_ROOT, control_topic
from .supervisor import STATUS_QOS


class ModeClient(Node):
    def __init__(self, drone: int, mode: str) -> None:
        super().__init__(f"{mode}_mode_client_drone_{drone}_{os.getpid()}")
        self.drone = drone
        self.mode = mode
        self.publisher = self.create_publisher(
            Bool, control_topic(drone, f"{mode}_mode"), 10
        )
        self.create_subscription(
            String, control_topic(drone, "status"), self._on_status, STATUS_QOS
        )
        self.last_status_at = -1.0
        self.last_summary = ""

    def _on_status(self, message: String) -> None:
        self.last_status_at = time.monotonic()
        try:
            status = json.loads(message.data)
            summary = (
                f"连接正常 | mode={status['control_mode']} | motors={status['motors_enabled']} | "
                f"origin={status['origin_ready']} | pose_fresh={status['pose_fresh']}"
            )
        except (KeyError, TypeError, json.JSONDecodeError):
            summary = "收到监督状态，但内容无法解析"
        if summary != self.last_summary:
            print(summary, flush=True)
            self.last_summary = summary


def run_mode(args: Any, mode: str) -> int:
    """Hold a mode heartbeat until Ctrl+C, then explicitly revoke it."""
    LOG_ROOT.mkdir(parents=True, exist_ok=True)
    lock_path = LOG_ROOT / f"{mode}_drone_{args.drone}.lock"
    lock_handle = lock_path.open("a+")
    try:
        fcntl.flock(lock_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock_handle.close()
        raise RuntimeError(f"drone_{args.drone} 已有 {mode} 模式进程") from exc
    node: ModeClient | None = None
    ros_initialized = False
    stop_signal: int | None = None
    previous_signal_handlers: dict[int, Any] = {}
    cleanup_errors: list[str] = []

    def request_orderly_shutdown(signum: int, _frame: Any) -> None:
        nonlocal stop_signal
        stop_signal = signum

    try:
        # Keep SIGINT managed through cleanup, so repeated Ctrl+C cannot skip
        # heartbeat revocation, node destruction, context shutdown, or unlock.
        for managed_signal in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous_signal_handlers[managed_signal] = signal.getsignal(managed_signal)
            signal.signal(managed_signal, request_orderly_shutdown)
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
        ros_initialized = True
        node = ModeClient(args.drone, mode)
        if mode == "keyboard":
            print(
                "键盘模式已请求；不会自动改变电机或飞行状态。地面时必须在 capture 窗口按 T 才起飞。\n"
                "窗口按键: W/S 前后，A/D 左右，Q/E 偏航，R/F 升降，T 起飞，L 降落，"
                "X 清零，Esc 释放，Space 拍照。",
                flush=True,
            )
        else:
            print(
                "鼠标水平偏航模式已请求；在 capture 窗口按住右键左右拖动。上下位移被忽略。\n"
                "本终端 Ctrl+C 只撤销鼠标偏航并恢复 Q/E，不关闭键盘、相机或仿真。",
                flush=True,
            )
        next_heartbeat = 0.0
        waiting_notice = False
        started = time.monotonic()
        while rclpy.ok() and stop_signal is None:
            now = time.monotonic()
            if now >= next_heartbeat:
                node.publisher.publish(Bool(data=True))
                next_heartbeat = now + 0.2
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                not waiting_notice
                and now - started > 3.0
                and node.last_status_at < 0.0
            ):
                print(
                    "仍在等待监督节点。请先用 main.py simulate 启动同一项目仿真；本命令不会另建世界。",
                    flush=True,
                )
                waiting_notice = True
    except KeyboardInterrupt:
        stop_signal = stop_signal or signal.SIGINT
    finally:
        try:
            if node is not None and ros_initialized:
                try:
                    if rclpy.ok():
                        for _ in range(3):
                            node.publisher.publish(Bool(data=False))
                            rclpy.spin_once(node, timeout_sec=0.04)
                except Exception as exc:
                    cleanup_errors.append(f"mode heartbeat revocation: {exc!r}")
                try:
                    if mode == "mouse":
                        print("鼠标模式已撤销；监督节点将清零偏航并恢复 Q/E。", flush=True)
                    else:
                        print("键盘模式已撤销；监督节点保持零速度，空中不会断电。", flush=True)
                except Exception as exc:
                    cleanup_errors.append(f"revocation notice: {exc!r}")
                try:
                    node.destroy_node()
                except Exception as exc:
                    cleanup_errors.append(f"destroy_node: {exc!r}")
            if ros_initialized:
                try:
                    rclpy.try_shutdown()
                except Exception as exc:
                    cleanup_errors.append(f"rclpy.try_shutdown: {exc!r}")
        finally:
            try:
                for managed_signal, previous in reversed(
                    tuple(previous_signal_handlers.items())
                ):
                    try:
                        signal.signal(managed_signal, previous)
                    except Exception as exc:
                        cleanup_errors.append(f"restore signal {managed_signal}: {exc!r}")
            finally:
                fcntl.flock(lock_handle.fileno(), fcntl.LOCK_UN)
                lock_handle.close()
        if cleanup_errors:
            print("警告：模式客户端清理未完全成功: " + "; ".join(cleanup_errors), file=sys.stderr)
    return 0

