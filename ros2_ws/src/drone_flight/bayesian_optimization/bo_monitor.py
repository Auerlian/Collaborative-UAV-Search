#!/usr/bin/env python3
"""Ultra-lightweight (~12 MB RAM, stdlib-only) live terminal dashboard for Bayesian Optimization.

Usage:
    # Auto-connects to local coordinator (:8765), or falls back to newest bo_logs/*.jsonl:
    python3 bo_monitor.py

    # Watch remote coordinator on partner/host laptop:
    python3 bo_monitor.py http://192.168.1.50:8765

    # Watch a specific .jsonl log file:
    python3 bo_monitor.py bo_logs/bo_run_20261128_184117.jsonl
"""
import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
import zlib

try:
    import termios
    import tty
    HAS_TERMIOS = True
except ImportError:
    HAS_TERMIOS = False

ANSI_RE = re.compile(r"\033\[[0-9;?]*[A-Za-z]")


def _vis_len(text: str) -> int:
    return len(ANSI_RE.sub("", text))


def _pad_ansi(text: str, width: int) -> str:
    vlen = _vis_len(text)
    if vlen >= width:
        return text
    return text + (" " * (width - vlen))


PARAM_NAMES = ['v_max', 'kr', 'kd', 'kdelta', 'kndrone', 'kddrone']
DEFAULT_BOUNDS = {
    'v_max': (1.2, 2.5),
    'kr': (0.6, 3.5),
    'kd': (0.6, 2.5),
    'kdelta': (3.8, 6.2),
    'kndrone': (0.0, 0.5),
    'kddrone': (0.5, 4.0),
}

# ANSI styles (pure terminal escapes — zero curses/GUI overhead)
RST = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"
GREEN = "\033[92m"
RED = "\033[91m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
MAGENTA = "\033[95m"
WHITE = "\033[97m"


def _fmt_dur(seconds: float) -> str:
    s = max(0, int(seconds))
    h, rem = divmod(s, 3600)
    m, sec = divmod(rem, 60)
    if h > 0:
        return f"{h:d}h {m:02d}m {sec:02d}s"
    return f"{m:02d}m {sec:02d}s"


def _bar(frac: float, width: int = 24, color: str = GREEN) -> str:
    f = max(0.0, min(1.0, frac))
    filled = int(round(f * width))
    return f"{color}{'█' * filled}{DIM}{'░' * (width - filled)}{RST}"


def _param_gauge(val: float, lo: float, hi: float, width: int = 12) -> str:
    if hi <= lo:
        return ""
    pos = int(round(max(0.0, min(1.0, (val - lo) / (hi - lo))) * (width - 1)))
    chars = ["─"] * width
    chars[pos] = "●"
    out = "".join(chars)
    out = out[:pos] + f"{CYAN}●{DIM}" + out[pos + 1:]
    return f"{DIM}[{out}]{RST}"


def _stage_badge(stg: dict | None, label: str) -> str:
    if not stg:
        return f"{DIM}{label}:--{RST}"
    passed = stg.get("pass", False)
    pen = stg.get("pen", 0.0)
    if passed:
        return f"{GREEN}{label}:PASS({pen:.0f}){RST}"
    return f"{RED}{label}:FAIL({pen:.0f}){RST}"


def _fetch_http_status(url: str, timeout: float = 8.0) -> dict | None:
    endpoint = url.rstrip("/") + "/status"
    try:
        with urllib.request.urlopen(endpoint, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError):
        return None


def _load_jsonl_status(path: Path) -> dict:
    trials = []
    best_pen = float("inf")
    best_params = None
    best_trial = None
    best_worker = None
    total_epochs = 40

    # Try reading header of matching .log file for target epochs
    log_companion = path.with_suffix(".log")
    if log_companion.is_file():
        try:
            with open(log_companion, "r", encoding="utf-8") as lf:
                first_line = lf.readline()
                for tok in first_line.split():
                    if tok.startswith("epochs=") or tok.startswith("target_epochs="):
                        total_epochs = int(tok.split("=", 1)[1])
        except (OSError, ValueError):
            pass

    if path.is_file():
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rec = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if rec.get("type") == "summary" and "epochs" in rec:
                    total_epochs = int(rec["epochs"])
                    continue
                if rec.get("type") != "trial":
                    continue

                stages_raw = rec.get("stages") or {}
                stg_short = {}
                for k in ("1", "2", "3"):
                    s = stages_raw.get(k)
                    if not s:
                        continue
                    if s.get("boot_failed"):
                        stg_short[k] = {"pass": False, "pen": 15000.0}
                    else:
                        drones = s.get("drones") or []
                        all_pass = bool(drones) and all(d.get("status") == "success" for d in drones)
                        stg_short[k] = {"pass": all_pass, "pen": s.get("stage_penalty", 0.0)}

                pen = float(rec.get("total_penalty", float("inf")))
                t_num = int(rec.get("trial", len(trials) + 1))
                w_id = rec.get("worker_id", "local")
                params = rec.get("params") or {}
                trials.append({
                    "trial": t_num,
                    "worker_id": w_id,
                    "warm_start": rec.get("warm_start", False),
                    "params": params,
                    "total_penalty": pen,
                    "duration_s": rec.get("duration_s", 0.0),
                    "stages": stg_short,
                })
                if pen < best_pen:
                    best_pen = pen
                    best_params = params
                    best_trial = t_num
                    best_worker = w_id

    mtime_age = time.time() - path.stat().st_mtime if path.is_file() else 0.0
    return {
        "source_label": f"Local JSONL ({path.name}, updated {_fmt_dur(mtime_age)} ago)",
        "uptime_s": 0.0,
        "total_epochs": max(total_epochs, len(trials)),
        "warm_start_count": sum(1 for t in trials if t.get("warm_start")),
        "completed_count": len(trials),
        "in_flight_count": 0,
        "done": False,
        "best_penalty": round(best_pen, 4) if math.isfinite(best_pen) else None,
        "best_params": best_params,
        "best_trial": best_trial,
        "best_worker": best_worker,
        "bounds": DEFAULT_BOUNDS,
        "in_flight": [],
        "trials": trials,
    }


def _find_latest_jsonl(bo_logs_dir: Path) -> Path | None:
    if not bo_logs_dir.is_dir():
        return None
    files = sorted(bo_logs_dir.glob("*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True)
    return files[0] if files else None


class FloorplanMap:
    """Renders the SDF room layout and live local drone positions as a compact Unicode map."""

    BOX_CHARS = {
        0b0000: " ",
        0b0001: "─", 0b0010: "─", 0b0011: "─",
        0b0100: "│", 0b1000: "│", 0b1100: "│",
        0b0101: "┌", 0b0110: "┐", 0b1001: "└", 0b1010: "┘",
        0b1101: "├", 0b1110: "┤", 0b0111: "┬", 0b1011: "┴",
        0b1111: "┼",
    }

    def __init__(self, root_dir: Path, width: int = 48, height: int = 13):
        self.width = width
        self.height = height
        self.xmin, self.xmax = -10.05, 10.05
        self.ymin, self.ymax = -7.55, 7.55
        self.spawns: list[tuple[float, float]] = []
        self.base_grid: list[list[str]] = [[" "] * width for _ in range(height)]
        self.loaded = False

        sdf_path = root_dir / "world.sdf"
        if not sdf_path.is_file():
            sdf_path = root_dir / "px4_demo" / "test_room.sdf"
        if sdf_path.is_file():
            self._load_sdf(sdf_path)

    def _to_cell(self, x: float, y: float) -> tuple[int, int]:
        c = int(round((x - self.xmin) / max(1e-6, self.xmax - self.xmin) * (self.width - 1)))
        r = int(round((self.ymax - y) / max(1e-6, self.ymax - self.ymin) * (self.height - 1)))
        return max(0, min(self.height - 1, r)), max(0, min(self.width - 1, c))

    def _load_sdf(self, sdf_path: Path):
        try:
            tree = ET.parse(sdf_path)
            world = tree.getroot().find("world")
            if world is None:
                return
        except Exception:
            return

        segs = []
        for frame in world.findall("frame"):
            if (frame.get("name") or "").startswith("drone_spawn_"):
                vals = [float(v) for v in (frame.findtext("pose") or "0 0 0").split()]
                if len(vals) >= 2:
                    self.spawns.append((vals[0], vals[1]))

        for model in world.findall("model"):
            if "wall" not in (model.get("name") or ""):
                continue
            for coll in model.findall(".//collision"):
                pose_txt = coll.findtext("pose")
                size_txt = coll.findtext(".//box/size")
                if not pose_txt or not size_txt:
                    continue
                pose = [float(v) for v in pose_txt.split()]
                sz = [float(v) for v in size_txt.split()]
                if len(pose) >= 3 and len(sz) >= 3 and sz[2] > 1.0:
                    segs.append((
                        pose[0] - sz[0] / 2.0, pose[0] + sz[0] / 2.0,
                        pose[1] - sz[1] / 2.0, pose[1] + sz[1] / 2.0,
                        sz[0] >= sz[1],
                    ))

        if not segs:
            return

        self.xmin = min(s[0] for s in segs)
        self.xmax = max(s[1] for s in segs)
        self.ymin = min(s[2] for s in segs)
        self.ymax = max(s[3] for s in segs)

        wall_mask = [[0] * self.width for _ in range(self.height)]  # bit1=H, bit2=V
        for x0, x1, y0, y1, is_horiz in segs:
            if is_horiz:
                r, c0 = self._to_cell(x0, 0.5 * (y0 + y1))
                _, c1 = self._to_cell(x1, 0.5 * (y0 + y1))
                for c in range(min(c0, c1), max(c0, c1) + 1):
                    wall_mask[r][c] |= 1
            else:
                r0, c = self._to_cell(0.5 * (x0 + x1), y1)
                r1, _ = self._to_cell(0.5 * (x0 + x1), y0)
                for r in range(min(r0, r1), max(r0, r1) + 1):
                    wall_mask[r][c] |= 2

        for r in range(self.height):
            for c in range(self.width):
                m = wall_mask[r][c]
                if not m:
                    continue
                bits = 0
                if (m & 1):
                    if c + 1 < self.width and wall_mask[r][c + 1]:
                        bits |= 0b0001  # right
                    if c - 1 >= 0 and wall_mask[r][c - 1]:
                        bits |= 0b0010  # left
                    if not (bits & 0b0011):
                        bits |= 0b0011
                if (m & 2):
                    if r + 1 < self.height and wall_mask[r + 1][c]:
                        bits |= 0b0100  # down
                    if r - 1 >= 0 and wall_mask[r - 1][c]:
                        bits |= 0b1000  # up
                    if not (bits & 0b1100):
                        bits |= 0b1100
                self.base_grid[r][c] = self.BOX_CHARS.get(bits, "┼")

        self.loaded = True

    def render(self, drones: dict[int, dict], ros_status: str) -> list[str]:
        if not self.loaded:
            return []

        now = time.time()
        # Start with colored base grid
        grid = [[f"{DIM}{ch}{RST}" if ch != " " else " " for ch in row] for row in self.base_grid]

        # Mark spawn origin lightly
        if self.spawns:
            sr, sc = self._to_cell(self.spawns[0][0], self.spawns[0][1])
            if self.base_grid[sr][sc] == " ":
                grid[sr][sc] = f"{DIM}S{RST}"

        colors = {1: CYAN, 2: YELLOW, 3: MAGENTA}
        active_legend = []

        # Draw trails first, then live drone icons on top
        for did in (1, 2, 3):
            info = drones.get(did)
            if not info or (now - info["ts"]) > 4.5:
                continue
            col = colors.get(did, WHITE)
            for tx, ty in info.get("trail", []):
                tr, tc = self._to_cell(tx, ty)
                if self.base_grid[tr][tc] == " ":
                    grid[tr][tc] = f"{DIM}{col}·{RST}"

        for did in (1, 2, 3):
            info = drones.get(did)
            if not info or (now - info["ts"]) > 4.5:
                continue
            col = colors.get(did, WHITE)
            dr, dc = self._to_cell(info["x"], info["y"])
            grid[dr][dc] = f"{BOLD}{col}{did}{RST}"
            active_legend.append(
                f"{BOLD}{col}D{did}{RST}({info['x']:+.1f},{info['y']:+.1f},z={info['z']:.1f}m)"
            )

        out = [f" {BOLD}LOCAL DRONE MAP{RST}  {DIM}({ros_status} | S=spawn, 1/2/3=drones, ·=trail){RST}"]
        for row in grid:
            out.append("   " + "".join(row))
        if active_legend:
            out.append("   " + "   ".join(active_legend))
        else:
            out.append(f"   {DIM}Waiting for local sim telemetry (/evaluation/drone_*/ground_truth)...{RST}")
        return out


class LocalDroneTracker:
    """Optional background ROS 2 subscriber for local live drone positions (zero impact on BO)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.drones: dict[int, dict] = {}
        self.status = "ROS 2 not sourced"
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def snapshot(self) -> tuple[dict[int, dict], str]:
        with self.lock:
            snap = {
                did: {
                    "x": d["x"], "y": d["y"], "z": d["z"], "ts": d["ts"],
                    "trail": list(d["trail"]),
                }
                for did, d in self.drones.items()
            }
            return snap, self.status

    def _run(self):
        os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
        default_domain = 10 + (zlib.crc32(socket.gethostname().encode("utf-8")) % 89)
        os.environ.setdefault("ROS_DOMAIN_ID", str(default_domain))
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
            from nav_msgs.msg import Odometry
        except Exception:
            self.status = "source /opt/ros/jazzy/setup.bash for live dots"
            return

        try:
            rclpy.init(args=None)
            node = Node(f"bo_monitor_map_{os.getpid()}")
            qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            )

            def _make_cb(did: int):
                def _cb(msg):
                    p = msg.pose.pose.position
                    x, y, z = float(p.x), float(p.y), float(p.z)
                    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                        return
                    now = time.time()
                    with self.lock:
                        cur = self.drones.get(did)
                        if cur is None or (now - cur["ts"]) > 4.5 or math.hypot(x - cur["x"], y - cur["y"]) > 2.5:
                            trail = deque([(x, y)], maxlen=45)
                        else:
                            trail = cur["trail"]
                            if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) >= 0.35:
                                trail.append((x, y))
                        self.drones[did] = {"x": x, "y": y, "z": z, "ts": now, "trail": trail}
                return _cb

            for did in (1, 2, 3):
                node.create_subscription(
                    Odometry,
                    f"/evaluation/drone_{did}/ground_truth",
                    _make_cb(did),
                    qos,
                )

            with self.lock:
                self.status = f"live ROS2 domain={os.environ['ROS_DOMAIN_ID']}"

            while not self._stop.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.15)

            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            with self.lock:
                self.status = "ROS2 map listener unavailable"

    def stop(self):
        self._stop.set()


def _build_dashboard_sections(
    state: dict,
    source_title: str,
    floorplan: FloorplanMap | None = None,
    drone_tracker: LocalDroneTracker | None = None,
    show_map: bool = True,
) -> tuple[list[str], list[str], int]:
    term_sz = shutil.get_terminal_size((120, 35))
    cols = max(78, min(148, term_sz.columns))
    sep = f"{DIM}{'─' * cols}{RST}"
    header: list[str] = []
    body: list[str] = []

    done_n = state.get("completed_count", 0)
    total_n = max(1, state.get("total_epochs", 1))
    inf_n = state.get("in_flight_count", 0)
    warm_n = state.get("warm_start_count", 0)
    frac = done_n / total_n

    live_durs = [t["duration_s"] for t in state.get("trials", []) if not t.get("warm_start") and t.get("duration_s", 0) > 0]
    eta_str = ""
    if live_durs and done_n < total_n:
        avg_s = sum(live_durs) / len(live_durs)
        workers_eff = max(1, inf_n)
        rem_s = ((total_n - done_n) * avg_s) / workers_eff
        eta_str = f" | ETA ~{_fmt_dur(rem_s)}"

    status_tag = f"{GREEN}COMPLETE{RST}" if state.get("done") else f"{CYAN}RUNNING{RST}"
    now_str = datetime.now().strftime("%H:%M:%S")
    header.append(f"{BOLD}{WHITE} Bayesian Optimization Live Monitor {RST} [{status_tag}]  {DIM}{now_str}{RST}")
    header.append(f" {DIM}Source:{RST} {source_title}")
    warm_note = f" ({warm_n} warm-start)" if warm_n else ""
    header.append(
        f" {BOLD}Epoch :{RST} {_bar(frac, 26)}  {BOLD}{done_n}/{total_n}{RST}{warm_note} "
        f"| Active Workers: {BOLD}{YELLOW}{inf_n}{RST}{eta_str}"
    )
    header.append(sep)

    # Best result & parameters section
    best_pen = state.get("best_penalty")
    best_params = state.get("best_params")
    best_trial_num = state.get("best_trial")
    best_worker = state.get("best_worker")
    bounds = state.get("bounds") or DEFAULT_BOUNDS

    left_lines: list[str] = []
    if best_pen is not None and best_params:
        best_obj = next((t for t in state.get("trials", []) if t["trial"] == best_trial_num), None)
        stgs = (best_obj or {}).get("stages") or {}
        clean_sweep = all(k in stgs and stgs[k].get("pass") for k in ("1", "2", "3"))
        sweep_badge = (
            f" {BOLD}{GREEN}★ ALL 3 PASS ★{RST}"
            if clean_sweep
            else f" {YELLOW}(partial){RST}"
        )
        left_lines.append(
            f" {BOLD}{GREEN}BEST:{RST} {BOLD}{WHITE}{best_pen:.3f}{RST} "
            f"(T#{best_trial_num} on {CYAN}{best_worker}{RST}){sweep_badge}"
        )
        if stgs:
            left_lines.append(
                f"   {_stage_badge(stgs.get('1'), '1d')}  "
                f"{_stage_badge(stgs.get('2'), '2d')}  "
                f"{_stage_badge(stgs.get('3'), '3d')}"
            )
        p_cells = []
        for k in PARAM_NAMES:
            if k in best_params:
                lo, hi = bounds.get(k, DEFAULT_BOUNDS[k])
                val = float(best_params[k])
                p_cells.append(f"{BOLD}{k:<7}{RST} {WHITE}{val:6.4f}{RST} {_param_gauge(val, lo, hi, 8)} {DIM}[{lo}..{hi}]{RST}")
        for row_i in range(0, len(p_cells), 2):
            left = p_cells[row_i]
            right = p_cells[row_i + 1] if row_i + 1 < len(p_cells) else ""
            left_lines.append(f"  {left}   {right}")
    else:
        left_lines.append(f" {YELLOW}Waiting for first trial to finish...{RST}")

    left_lines.append("")

    # Active workers in flight
    in_flight = state.get("in_flight") or []
    left_lines.append(f" {BOLD}ACTIVE WORKERS IN FLIGHT ({len(in_flight)}){RST}")
    if not in_flight:
        left_lines.append(f"   {DIM}No active workers reported (or watching offline JSONL).{RST}")
    else:
        for inf in in_flight:
            p = inf.get("params") or {}
            p_short = " ".join(f"{k}={p[k]:.2f}" for k in PARAM_NAMES if k in p)
            partial = inf.get("partial_stages") or {}
            done_badges = []
            for k in ("1", "2", "3"):
                if k in partial:
                    s = partial[k]
                    drones = s.get("drones") or []
                    ok = (not s.get("boot_failed")) and bool(drones) and all(d.get("status") == "success" for d in drones)
                    done_badges.append(_stage_badge({"pass": ok, "pen": s.get("stage_penalty", 0.0)}, f"{k}d"))
            badges_str = (" [" + " ".join(done_badges) + "]") if done_badges else ""
            left_lines.append(
                f"  {YELLOW}▶{RST} {BOLD}{CYAN}{inf['worker_id']:<8}{RST} "
                f"T#{inf['trial']:<2} {BOLD}{MAGENTA}{inf.get('stage', '?'):<12}{RST} "
                f"{_fmt_dur(inf.get('elapsed_s', 0))}{badges_str}"
            )
            left_lines.append(f"    {DIM}{p_short}{RST}")

    map_lines: list[str] = []
    if show_map and floorplan is not None and floorplan.loaded:
        drones_snap, ros_st = drone_tracker.snapshot() if drone_tracker else ({}, "static layout")
        map_lines = floorplan.render(drones_snap, ros_st)

    # Put map side-by-side on wide terminals so past trials fit directly on screen
    if map_lines and cols >= 128:
        left_w = max(72, cols - 56)
        n_rows = max(len(left_lines), len(map_lines))
        for i in range(n_rows):
            l_txt = left_lines[i] if i < len(left_lines) else ""
            r_txt = map_lines[i] if i < len(map_lines) else ""
            body.append(f"{_pad_ansi(l_txt, left_w)} {DIM}│{RST}{r_txt}")
        body.append(sep)
    else:
        body.extend(left_lines)
        body.append(sep)
        if map_lines:
            body.extend(map_lines)
            body.append(sep)

    # Top 3 Leaderboard
    trials = state.get("trials") or []
    if trials:
        ranked = sorted(trials, key=lambda t: t["total_penalty"])[:3]
        body.append(f" {BOLD}TOP 3 LEADERBOARD{RST}")
        for rank, t in enumerate(ranked, 1):
            st = t.get("stages") or {}
            p = t.get("params") or {}
            medal = f"{GREEN}#{rank}{RST}" if rank == 1 else f"{CYAN}#{rank}{RST}"
            body.append(
                f"   {medal} T{t['trial']:02d} ({t['worker_id'][:10]:<10}) "
                f"Pen={BOLD}{t['total_penalty']:9.2f}{RST} | "
                f"{_stage_badge(st.get('1'), '1d')} {_stage_badge(st.get('2'), '2d')} {_stage_badge(st.get('3'), '3d')} | "
                f"{DIM}v={p.get('v_max', 0):.2f} kr={p.get('kr', 0):.2f} kd={p.get('kd', 0):.2f} kδ={p.get('kdelta', 0):.2f}{RST}"
            )
        body.append(sep)

        # ALL completed trials (newest first so latest results are immediately visible, scrollable to all)
        body.append(f" {BOLD}ALL COMPLETED TRIALS ({len(trials)}, newest first){RST}")
        for t in reversed(trials):
            st = t.get("stages") or {}
            p = t.get("params") or {}
            star = f"{GREEN}★{RST}" if t["trial"] == best_trial_num else " "
            warm_tag = f" {DIM}(warm){RST}" if t.get("warm_start") else ""
            dur_sfx = f" ({_fmt_dur(t['duration_s'])})" if t.get("duration_s", 0) > 0 else ""
            body.append(
                f"  {star}T{t['trial']:02d} [{t['worker_id'][:10]:<10}] "
                f"{t['total_penalty']:9.2f} | "
                f"{_stage_badge(st.get('1'), '1d')} {_stage_badge(st.get('2'), '2d')} {_stage_badge(st.get('3'), '3d')} | "
                f"{DIM}v={p.get('v_max', 0):.2f} kr={p.get('kr', 0):.2f} kd={p.get('kd', 0):.2f} "
                f"kδ={p.get('kdelta', 0):.2f} kn={p.get('kndrone', 0):.2f} kdd={p.get('kddrone', 0):.2f}{dur_sfx}{RST}{warm_tag}"
            )

    return header, body, term_sz.lines


def render_dashboard(
    state: dict,
    source_title: str,
    floorplan: FloorplanMap | None = None,
    drone_tracker: LocalDroneTracker | None = None,
    show_map: bool = True,
    scroll_offset: int = 0,
    interactive: bool = False,
) -> tuple[str, int]:
    header, body, term_rows = _build_dashboard_sections(
        state, source_title, floorplan=floorplan, drone_tracker=drone_tracker, show_map=show_map
    )

    if not interactive:
        footer = f"{DIM} Press Ctrl+C to close monitor (does not affect running optimization).{RST}"
        return "\n".join(header + body + [footer]), 0

    body_height = max(5, term_rows - len(header) - 1)
    max_scroll = max(0, len(body) - body_height)
    scroll_offset = max(0, min(scroll_offset, max_scroll))
    visible_body = body[scroll_offset : scroll_offset + body_height]

    end_row = min(len(body), scroll_offset + len(visible_body))
    if max_scroll > 0:
        scroll_info = f"rows {scroll_offset + 1}-{end_row}/{len(body)} (↑/↓ PgUp/PgDn Home/End)"
    else:
        scroll_info = f"all {len(body)} rows visible"
    map_hint = "m:hide map" if show_map else "m:show map"
    footer = f"{DIM} {scroll_info} | {map_hint} | q / Ctrl+C: quit (BO keeps running){RST}"
    return "\n".join(header + visible_body + [footer]), scroll_offset


def _read_key_nonblocking(timeout: float = 0.05) -> str | None:
    if not HAS_TERMIOS or not sys.stdin.isatty():
        time.sleep(timeout)
        return None
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if not rlist:
        return None
    fd = sys.stdin.fileno()
    ch = os.read(fd, 1)
    if ch == b"\x1b":
        # Read escape sequence (arrows / PgUp / PgDn / Home / End)
        seq = b""
        for _ in range(5):
            r2, _, _ = select.select([sys.stdin], [], [], 0.01)
            if not r2:
                break
            c2 = os.read(fd, 1)
            seq += c2
            if c2.isalpha() or c2 == b"~":
                break
        if seq in (b"[A", b"OA"):
            return "UP"
        if seq in (b"[B", b"OB"):
            return "DOWN"
        if seq == b"[5~":
            return "PGUP"
        if seq == b"[6~":
            return "PGDN"
        if seq in (b"[H", b"[1~", b"OH"):
            return "HOME"
        if seq in (b"[F", b"[4~", b"OF"):
            return "END"
        return None
    if ch == b"\x03":
        return "QUIT"
    try:
        return ch.decode("utf-8", errors="ignore")
    except Exception:
        return None


def _load_state(target: str, bo_logs_dir: Path) -> tuple[dict, str]:
    if target.startswith("http://") or target.startswith("https://"):
        state = _fetch_http_status(target)
        if state is not None:
            return state, f"Coordinator {target} (up {_fmt_dur(state.get('uptime_s', 0))})"
        latest = _find_latest_jsonl(bo_logs_dir)
        if latest is not None:
            st = _load_jsonl_status(latest)
            return st, f"{YELLOW}Coordinator {target} offline{RST} -> showing {st['source_label']}"
        return {
            "completed_count": 0,
            "total_epochs": 20,
            "in_flight_count": 0,
            "trials": [],
            "in_flight": [],
        }, f"{RED}Waiting for coordinator at {target}...{RST}"
    p = Path(target).expanduser()
    st = _load_jsonl_status(p)
    return st, st["source_label"]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "target",
        nargs="?",
        default="http://127.0.0.1:8765",
        help="Coordinator URL (http://IP:8765) or path to a .jsonl log file",
    )
    parser.add_argument("--interval", type=float, default=2.5, help="Refresh interval in seconds (default: 2.5)")
    parser.add_argument("--once", action="store_true", help="Print status once and exit")
    parser.add_argument("--no-map", action="store_true", help="Hide the live ASCII drone floorplan map")
    args = parser.parse_args()

    root_dir = Path(__file__).resolve().parent
    bo_logs_dir = root_dir / "bo_logs"
    floorplan = FloorplanMap(root_dir)
    show_map = (not args.no_map) and floorplan.loaded
    drone_tracker = None
    if floorplan.loaded and not args.once:
        drone_tracker = LocalDroneTracker()
        drone_tracker.start()

    if os.name == "nt":
        try:
            import ctypes
            k32 = ctypes.windll.kernel32
            k32.SetConsoleMode(k32.GetStdHandle(-11), 7)
        except Exception:
            pass

    if args.once:
        state, source_title = _load_state(args.target, bo_logs_dir)
        output, _ = render_dashboard(
            state, source_title, floorplan=floorplan, drone_tracker=drone_tracker,
            show_map=show_map, interactive=False,
        )
        print(output)
        return

    use_alt_screen = sys.stdout.isatty()
    old_tty_attrs = None
    if use_alt_screen:
        sys.stdout.write("\033[?1049h\033[?25l")
        sys.stdout.flush()
    if HAS_TERMIOS and sys.stdin.isatty():
        try:
            old_tty_attrs = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        except Exception:
            old_tty_attrs = None

    scroll_offset = 0
    refresh_interval = max(0.4, args.interval)
    last_fetch = 0.0
    state, source_title = _load_state(args.target, bo_logs_dir)
    last_fetch = time.monotonic()

    try:
        while True:
            now = time.monotonic()
            if (now - last_fetch) >= refresh_interval:
                state, source_title = _load_state(args.target, bo_logs_dir)
                last_fetch = now

            output, scroll_offset = render_dashboard(
                state,
                source_title,
                floorplan=floorplan,
                drone_tracker=drone_tracker,
                show_map=show_map,
                scroll_offset=scroll_offset,
                interactive=use_alt_screen,
            )
            sys.stdout.write("\033[H\033[2J" + output)
            sys.stdout.flush()

            # Responsive key handling while waiting for next data refresh
            wait_until = time.monotonic() + refresh_interval
            while time.monotonic() < wait_until:
                key = _read_key_nonblocking(timeout=0.06)
                if key is None:
                    continue
                if key in ("QUIT", "q", "Q"):
                    return
                if key in ("UP", "k", "K"):
                    scroll_offset = max(0, scroll_offset - 1)
                elif key in ("DOWN", "j", "J"):
                    scroll_offset += 1
                elif key == "PGUP":
                    scroll_offset = max(0, scroll_offset - 10)
                elif key == "PGDN":
                    scroll_offset += 10
                elif key in ("HOME", "g"):
                    scroll_offset = 0
                elif key in ("END", "G"):
                    scroll_offset = 10_000
                elif key in ("m", "M"):
                    show_map = not show_map
                    scroll_offset = 0
                else:
                    continue
                # Instant redraw on key press
                output, scroll_offset = render_dashboard(
                    state,
                    source_title,
                    floorplan=floorplan,
                    drone_tracker=drone_tracker,
                    show_map=show_map,
                    scroll_offset=scroll_offset,
                    interactive=use_alt_screen,
                )
                sys.stdout.write("\033[H\033[2J" + output)
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if old_tty_attrs is not None:
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_tty_attrs)
            except Exception:
                pass
        if drone_tracker is not None:
            drone_tracker.stop()
        if use_alt_screen:
            sys.stdout.write("\033[?25h\033[?1049l")
            sys.stdout.flush()
        print(f"{DIM}Monitor closed.{RST}")


if __name__ == "__main__":
    main()
