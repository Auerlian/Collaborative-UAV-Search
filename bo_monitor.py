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
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import sys
import time
import urllib.error
import urllib.request


PARAM_NAMES = ['v_max', 'kr', 'kd', 'kdelta', 'kndrone', 'kddrone']
DEFAULT_BOUNDS = {
    'v_max': (1.8, 2.7),
    'kr': (0.6, 3.5),
    'kd': (0.6, 2.5),
    'kdelta': (3.8, 6.2),
    'kndrone': (0.45, 1.5),
    'kddrone': (0.5, 6.0),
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


def render_dashboard(state: dict, source_title: str) -> str:
    cols = max(78, min(120, shutil.get_terminal_size((100, 35)).columns))
    sep = f"{DIM}{'─' * cols}{RST}"
    lines = []

    done_n = state.get("completed_count", 0)
    total_n = max(1, state.get("total_epochs", 1))
    inf_n = state.get("in_flight_count", 0)
    warm_n = state.get("warm_start_count", 0)
    frac = done_n / total_n

    # Estimate ETA from non-warm-start durations
    live_durs = [t["duration_s"] for t in state.get("trials", []) if not t.get("warm_start") and t.get("duration_s", 0) > 0]
    eta_str = ""
    if live_durs and done_n < total_n:
        avg_s = sum(live_durs) / len(live_durs)
        workers_eff = max(1, inf_n)
        rem_s = ((total_n - done_n) * avg_s) / workers_eff
        eta_str = f" | ETA ~{_fmt_dur(rem_s)}"

    status_tag = f"{GREEN}COMPLETE{RST}" if state.get("done") else f"{CYAN}RUNNING{RST}"
    now_str = datetime.now().strftime("%H:%M:%S")
    lines.append(f"{BOLD}{WHITE} Bayesian Optimization Live Monitor {RST} [{status_tag}]  {DIM}{now_str}{RST}")
    lines.append(f" {DIM}Source:{RST} {source_title}")
    warm_note = f" ({warm_n} warm-start)" if warm_n else ""
    lines.append(
        f" {BOLD}Epoch :{RST} {_bar(frac, 26)}  {BOLD}{done_n}/{total_n}{RST}{warm_note} "
        f"| Active Workers: {BOLD}{YELLOW}{inf_n}{RST}{eta_str}"
    )
    lines.append(sep)

    # Best result & parameters section
    best_pen = state.get("best_penalty")
    best_params = state.get("best_params")
    best_trial_num = state.get("best_trial")
    best_worker = state.get("best_worker")
    bounds = state.get("bounds") or DEFAULT_BOUNDS

    if best_pen is not None and best_params:
        best_obj = next((t for t in state.get("trials", []) if t["trial"] == best_trial_num), None)
        stgs = (best_obj or {}).get("stages") or {}
        clean_sweep = all(k in stgs and stgs[k].get("pass") for k in ("1", "2", "3"))
        sweep_badge = (
            f"  {BOLD}{GREEN}★ ALL 3 STAGES ZERO-CRASH PASS ★{RST}"
            if clean_sweep
            else f"  {YELLOW}(partial stage pass){RST}"
        )
        lines.append(
            f" {BOLD}{GREEN}BEST PENALTY:{RST} {BOLD}{WHITE}{best_pen:.3f}{RST}  "
            f"(Trial #{best_trial_num} on {CYAN}{best_worker}{RST}){sweep_badge}"
        )
        if stgs:
            lines.append(
                f"   Stages: {_stage_badge(stgs.get('1'), '1d')}   "
                f"{_stage_badge(stgs.get('2'), '2d')}   "
                f"{_stage_badge(stgs.get('3'), '3d')}"
            )
        p_cells = []
        for k in PARAM_NAMES:
            if k in best_params:
                lo, hi = bounds.get(k, DEFAULT_BOUNDS[k])
                val = float(best_params[k])
                p_cells.append(f"{BOLD}{k:<7}{RST} {WHITE}{val:6.4f}{RST} {_param_gauge(val, lo, hi, 10)} {DIM}[{lo}..{hi}]{RST}")
        for row_i in range(0, len(p_cells), 2):
            left = p_cells[row_i]
            right = p_cells[row_i + 1] if row_i + 1 < len(p_cells) else ""
            lines.append(f"   {left}    {right}")
    else:
        lines.append(f" {YELLOW}Waiting for first trial to finish...{RST}")
    lines.append(sep)

    # Active workers in flight
    in_flight = state.get("in_flight") or []
    lines.append(f" {BOLD}ACTIVE WORKERS IN FLIGHT ({len(in_flight)}){RST}")
    if not in_flight:
        lines.append(f"   {DIM}No active workers reported (or watching offline JSONL file).{RST}")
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
            lines.append(
                f"   {YELLOW}▶{RST} {BOLD}{CYAN}{inf['worker_id']:<14}{RST} "
                f"Trial #{inf['trial']:<2} | Stage: {BOLD}{MAGENTA}{inf.get('stage', '?'):<12}{RST} "
                f"| {_fmt_dur(inf.get('elapsed_s', 0))}{badges_str}"
            )
            lines.append(f"     {DIM}{p_short}{RST}")
    lines.append(sep)

    # Top 3 Leaderboard
    trials = state.get("trials") or []
    if trials:
        ranked = sorted(trials, key=lambda t: t["total_penalty"])[:3]
        lines.append(f" {BOLD}TOP 3 LEADERBOARD{RST}")
        for rank, t in enumerate(ranked, 1):
            st = t.get("stages") or {}
            p = t.get("params") or {}
            medal = f"{GREEN}#{rank}{RST}" if rank == 1 else f"{CYAN}#{rank}{RST}"
            lines.append(
                f"   {medal} T{t['trial']:02d} ({t['worker_id'][:10]:<10}) "
                f"Pen={BOLD}{t['total_penalty']:9.2f}{RST} | "
                f"{_stage_badge(st.get('1'), '1d')} {_stage_badge(st.get('2'), '2d')} {_stage_badge(st.get('3'), '3d')} | "
                f"{DIM}v={p.get('v_max', 0):.2f} kr={p.get('kr', 0):.2f} kd={p.get('kd', 0):.2f} kδ={p.get('kdelta', 0):.2f}{RST}"
            )
        lines.append(sep)

        # Recent chronological trials (last 8)
        recent = trials[-8:]
        lines.append(f" {BOLD}RECENT TRIALS (showing last {len(recent)} of {len(trials)}){RST}")
        for t in recent:
            st = t.get("stages") or {}
            p = t.get("params") or {}
            star = f"{GREEN}★{RST}" if t["trial"] == best_trial_num else " "
            dur_sfx = f" ({_fmt_dur(t['duration_s'])})" if t.get("duration_s", 0) > 0 else ""
            lines.append(
                f"  {star}T{t['trial']:02d} [{t['worker_id'][:10]:<10}] "
                f"{t['total_penalty']:9.2f} | "
                f"{_stage_badge(st.get('1'), '1d')} {_stage_badge(st.get('2'), '2d')} {_stage_badge(st.get('3'), '3d')} | "
                f"{DIM}v={p.get('v_max', 0):.2f} kr={p.get('kr', 0):.2f} kd={p.get('kd', 0):.2f} "
                f"kδ={p.get('kdelta', 0):.2f} kn={p.get('kndrone', 0):.2f} kdd={p.get('kddrone', 0):.2f}{dur_sfx}{RST}"
            )

    lines.append(f"{DIM} Press Ctrl+C to close monitor (does not affect running optimization).{RST}")
    return "\n".join(lines)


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
    args = parser.parse_args()

    root_dir = Path(__file__).resolve().parent
    bo_logs_dir = root_dir / "bo_logs"

    # Enable ANSI colors on Windows terminals without spawning cmd.exe
    if os.name == "nt":
        try:
            import ctypes
            k32 = ctypes.windll.kernel32
            k32.SetConsoleMode(k32.GetStdHandle(-11), 7)
        except Exception:
            pass

    try:
        while True:
            target = args.target
            state = None
            source_title = target

            if target.startswith("http://") or target.startswith("https://"):
                state = _fetch_http_status(target)
                if state is not None:
                    source_title = f"Coordinator {target} (up {_fmt_dur(state.get('uptime_s', 0))})"
                else:
                    latest = _find_latest_jsonl(bo_logs_dir)
                    if latest is not None:
                        state = _load_jsonl_status(latest)
                        source_title = (
                            f"{YELLOW}Coordinator {target} offline{RST} -> showing {state['source_label']}"
                        )
                    else:
                        state = {
                            "completed_count": 0,
                            "total_epochs": 16,
                            "in_flight_count": 0,
                            "trials": [],
                            "in_flight": [],
                        }
                        source_title = f"{RED}Waiting for coordinator at {target}...{RST}"
            else:
                p = Path(target).expanduser()
                state = _load_jsonl_status(p)
                source_title = state["source_label"]

            output = render_dashboard(state, source_title)
            if args.once:
                print(output)
                return

            sys.stdout.write("\033[H\033[J" + output + "\n")
            sys.stdout.flush()
            time.sleep(max(0.5, args.interval))
    except KeyboardInterrupt:
        print(f"\n{DIM}Monitor closed.{RST}")


if __name__ == "__main__":
    main()
