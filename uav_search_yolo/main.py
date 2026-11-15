#!/usr/bin/env python3
"""Collaborative UAV manual flight and raw-image collection entry point."""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

from keybord_control.common import RAW_PHOTO_ROOT, apply_project_environment


def positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("必须是大于 0 的有限数")
    return number


def confidence_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or not 0 <= number <= 1:
        raise argparse.ArgumentTypeError("置信度必须在 0..1")
    return number


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "固定机载相机的人工飞行与原图采集工具。所有命令读取 current_others/project_config.json，"
            "因此共享同一个 ROS_DOMAIN_ID、GZ_PARTITION 和仿真实例。"
        ),
        epilog=(
            "建议顺序: simulate → keyboard → capture → 按需 mouse。capture 窗口获取焦点后，"
            "T 起飞、WASD/RF 移动、QE 或右键拖动偏航、Space 拍照、L 降落。"
        ),
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    simulate = subparsers.add_parser(
        "simulate",
        help="启动完整家具世界、ROS bridge 和唯一飞行监督节点",
        description="启动已有完整家具世界；不会自动起飞，也不会退回简单 target_visibility 场景。",
    )
    simulate.add_argument("--drones", type=int, choices=(1, 3), default=1, help="无人机数量 (默认: 1)")
    simulate.add_argument("--scene", choices=("ma52",), default="ma52",
                          help="legacy 旧世界；ma 120人场景；ma52 2026-11-15的新世界")
    simulate.add_argument(
        "--world",
        choices=("generated", "camera-positive", "camera-negative"),
        default="generated",
        help="完整世界: 正式 generated、目标可见测试或负视角测试 (默认: generated)",
    )
    simulate.add_argument("--no-gui", action="store_true", help="仅启动 Gazebo server，供自动验证使用")
    simulate.add_argument(
        "--horizontal-speed", type=positive_float, default=0.25, help="机体系水平速度上限 m/s (默认: 0.25)"
    )
    simulate.add_argument(
        "--vertical-speed", type=positive_float, default=0.15, help="机体系竖直速度上限 m/s (默认: 0.15)"
    )
    simulate.add_argument(
        "--yaw-rate", type=positive_float, default=0.30, help="整机偏航角速度上限 rad/s (默认: 0.30)"
    )
    simulate.add_argument(
        "--linear-acceleration", type=positive_float, default=0.60, help="线速度斜率上限 m/s² (默认: 0.60)"
    )
    simulate.add_argument(
        "--yaw-acceleration", type=positive_float, default=0.90, help="偏航速度斜率上限 rad/s² (默认: 0.90)"
    )
    simulate.add_argument(
        "--command-timeout", type=positive_float, default=0.35, help="窗口输入墙钟失效秒数 (默认: 0.35)"
    )
    simulate.add_argument(
        "--mode-timeout", type=positive_float, default=0.65, help="键盘/鼠标模式心跳失效秒数 (默认: 0.65)"
    )

    keyboard = subparsers.add_parser(
        "keyboard",
        help="启用 capture 窗口的人工键盘飞行输入",
        description="只发送模式心跳，不直接发布 cmd_vel；Ctrl+C 会撤销人工意图且不会空中断电。",
    )
    keyboard.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="无人机编号 (默认: 0)")

    capture = subparsers.add_parser(
        "capture",
        help="打开唯一操作窗口，显示相机/位姿并用 Space 保存原图",
        description=(
            "窗口同时接收键盘、鼠标和 Space；保存真实 /drone_N/image 原消息解码后的无叠字 PNG。"
        ),
    )
    capture.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="无人机编号 (默认: 0)")
    from keybord_control.yolo_detector import DEFAULT_WEIGHTS
    capture.add_argument("--detect", action="store_true", help="用交接的自定义 YOLO 权重实时检测")
    capture.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS, help="自定义模型权重路径")
    capture.add_argument("--conf", type=confidence_float, default=0.25, help="YOLO 检测置信度阈值")
    capture.add_argument("--imgsz", type=int, choices=(320, 480, 640, 960, 1280), default=640)
    capture.add_argument("--device", choices=("auto", "cpu", "0"), default="auto")
    capture.add_argument("--detect-fps", type=positive_float, default=10.0, help="最大推理频率；只处理最新帧")
    capture.add_argument("--integrated-mouse", action="store_true", help=argparse.SUPPRESS)
    capture.add_argument(
        "--output",
        type=Path,
        default=RAW_PHOTO_ROOT,
        help=f"会话根目录 (默认: {RAW_PHOTO_ROOT})",
    )
    capture.add_argument(
        "--image-max-age", type=positive_float, default=0.75, help="可拍图像最大墙钟年龄秒 (默认: 0.75)"
    )
    capture.add_argument(
        "--pose-max-delta", type=positive_float, default=0.075, help="仅近邻匹配允许的最大时间差秒 (默认: 0.075)"
    )

    mouse = subparsers.add_parser(
        "mouse",
        help="临时启用 capture 窗口右键拖动整机水平偏航",
        description=(
            "只发送鼠标模式心跳。Ctrl+C 仅退出本模式；监督节点清零鼠标偏航并恢复 Q/E。"
        ),
    )
    mouse.add_argument("--drone", type=int, choices=(0, 1, 2), default=0, help="无人机编号 (默认: 0)")
    run = subparsers.add_parser("run", help="一键启动场景、单机控制和相机")
    run.add_argument("--scene", choices=("ma52",), default="ma52")
    run.add_argument("--drones", type=int, choices=(1,), default=1)
    run.add_argument("--detect", action="store_true")
    run.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    run.add_argument("--conf", type=confidence_float, default=0.25)
    run.add_argument("--imgsz", type=int, choices=(320, 480, 640, 960, 1280), default=640)
    run.add_argument("--device", choices=("auto", "cpu", "0"), default="auto")
    run.add_argument("--detect-fps", type=positive_float, default=10.0)
    return parser


def main(argv: list[str] | None = None) -> int:
    project_config = apply_project_environment()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "simulate":
            from keybord_control.simulation import run_simulation

            return run_simulation(args, project_config)
        if args.command in {"keyboard", "mouse"}:
            from keybord_control.mode_client import run_mode

            return run_mode(args, args.command)
        if args.command == "capture":
            from keybord_control.capture_gui import run_capture

            return run_capture(args)
        if args.command == "run":
            from keybord_control.run_manager import run_all

            return run_all(args)
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"错误: {exc}", file=sys.stderr, flush=True)
        return 2
    parser.error(f"未知命令: {args.command}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())

