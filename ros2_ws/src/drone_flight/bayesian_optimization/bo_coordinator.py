#!/usr/bin/env python3
"""Asynchronous Distributed Bayesian Optimization Coordinator for Multi-Laptop Drone Tuning.

Run on the host laptop (Laptop 1):
    python3 bo_coordinator.py --epochs 16
    # Optional warm-start from previous logs:
    python3 bo_coordinator.py --epochs 16 --warm-start bo_logs/bo_run_*.jsonl

Workers on Laptop 1 and Laptop 2 connect over HTTP JSON:
    Laptop 1: ros2 run drone_flight drone_flight_test --no-gui --worker http://127.0.0.1:8765
    Laptop 2: ros2 run drone_flight drone_flight_test --no-gui --worker http://<LAPTOP1_WIFI_IP>:8765
"""
import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import socket
import threading
import time

from skopt import Optimizer
from skopt.space import Real


PARAM_NAMES = ['v_max', 'kr', 'kd', 'kdelta', 'kndrone', 'kddrone']
BOUNDS = [
    (1.2, 2.5),    # v_max   (true 1-drone top speed since alpha_ndrone(1) = 1.0)
    (0.6, 3.5),    # kr
    (0.6, 2.5),    # kd
    (3.8, 6.2),    # kdelta
    (0.0, 0.5),    # kndrone (decay per extra drone: exp(-kndrone * (n_drones - 1)))
    (0.5, 4.0),    # kddrone
]
INITIAL_PARAMS = [
    [1.6500, 1.5000, 1.5000, 5.2000, 0.1200, 1.5000],  # Test 1 Winner #1 (T#4:  593.3, balanced 1d/2d/3d pass)
    [1.9310, 1.3804, 1.7032, 4.1505, 0.2641, 3.4413],  # Test 1 Winner #2 (T#26: 599.1, fast + strong multi-drone damping)
    [1.9152, 1.4983, 1.1603, 3.9651, 0.1206, 2.2598],  # Diverse Good #3  (T#11: 1131.9, fast + agile low kdelta/kndrone)
    [1.3143, 1.4988, 0.7580, 5.3757, 0.1206, 2.3341],  # Diverse Good #4  (T#10: 3122.3, cautious low v_max/kd, high kdelta)
]


def _in_bounds(x: list[float]) -> bool:
    return len(x) == len(BOUNDS) and all(lo <= val <= hi for val, (lo, hi) in zip(x, BOUNDS))


def _norm_dist(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum(((va - vb) / (hi - lo)) ** 2 for va, vb, (lo, hi) in zip(a, b, BOUNDS)))


def _params_dict(x: list[float]) -> dict[str, float]:
    return {k: round(float(v), 4) for k, v in zip(PARAM_NAMES, x)}


class BOCoordinator:
    def __init__(
        self,
        total_epochs: int = 29,
        n_initial_points: int = 4,
        seed: int = 42,
        lease_timeout: float = 2700.0,
        log_dir: Path | None = None,
        warm_start_files: list[str] | None = None,
        log_prefix: str = "bo_shared_test2",
    ):
        self.lock = threading.Lock()
        self.ask_lock = threading.Lock()
        self.total_epochs = max(1, int(total_epochs))
        self.n_initial_points = max(1, int(n_initial_points))
        self.seed = int(seed)
        self.lease_timeout = float(lease_timeout)
        self.started_at = time.time()
        self.started_iso = datetime.now().isoformat(timespec="seconds")

        self.space = [Real(lo, hi, name=name) for (lo, hi), name in zip(BOUNDS, PARAM_NAMES)]
        self.init_sampler = Optimizer(self.space, n_initial_points=500, random_state=self.seed)

        self.completed: list[dict] = []
        self.in_flight: dict[int, dict] = {}
        self.pending_queue: list[list[float]] = [list(p) for p in INITIAL_PARAMS if _in_bounds(p)]
        self.next_trial_id = 1
        self.ask_seq = 0
        self.warm_start_count = 0
        self.summary_written = False

        self.best_penalty = float('inf')
        self.best_params: dict[str, float] | None = None
        self.best_trial: int | None = None
        self.best_worker: str | None = None

        root_dir = Path(__file__).resolve().parent
        self.log_dir = Path(log_dir).expanduser() if log_dir else (root_dir / "bo_logs")
        self.log_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_file = self.log_dir / f"{log_prefix}_{ts}.log"
        self.jsonl_file = self.log_dir / f"{log_prefix}_{ts}.jsonl"

        self._append_log(
            f"=== Shared Distributed BO Started {ts} | target_epochs={self.total_epochs} | seed={self.seed} ===\n"
            f"Text log : {self.log_file}\n"
            f"JSONL log: {self.jsonl_file}\n"
        )

        if warm_start_files:
            self._load_warm_start(warm_start_files)

    def _append_log(self, text: str):
        with open(self.log_file, "a", encoding="utf-8") as f:
            f.write(text if text.endswith("\n") else text + "\n")

    def _append_jsonl(self, record: dict):
        with open(self.jsonl_file, "a", encoding="utf-8") as f:
            f.write(json.dumps(record) + "\n")

    def _load_warm_start(self, paths: list[str]):
        loaded = 0
        for p_str in paths:
            p = Path(p_str).expanduser()
            if not p.is_file():
                continue
            with open(p, "r", encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        rec = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if rec.get("type") != "trial":
                        continue
                    params = rec.get("params") or {}
                    if not all(k in params for k in PARAM_NAMES):
                        continue
                    x = [float(params[k]) for k in PARAM_NAMES]
                    if not _in_bounds(x):
                        continue
                    y = float(rec["total_penalty"])
                    # Skip duplicates
                    if any(_norm_dist(x, c["x"]) < 1e-4 for c in self.completed):
                        continue
                    trial_id = self.next_trial_id
                    self.next_trial_id += 1
                    entry = {
                        "trial": trial_id,
                        "worker_id": rec.get("worker_id", f"warm_start:{p.name}"),
                        "warm_start": True,
                        "timestamp": rec.get("timestamp", self.started_iso),
                        "x": x,
                        "params": _params_dict(x),
                        "stages": rec.get("stages", {}),
                        "total_penalty": round(y, 3),
                        "duration_s": rec.get("duration_s", 0.0),
                    }
                    self.completed.append(entry)
                    self.pending_queue = [q for q in self.pending_queue if _norm_dist(q, x) > 1e-3]
                    if y < self.best_penalty:
                        self.best_penalty = y
                        self.best_params = entry["params"]
                        self.best_trial = trial_id
                        self.best_worker = entry["worker_id"]
                    self._append_jsonl({"type": "trial", **entry, "best_penalty_so_far": round(self.best_penalty, 3)})
                    loaded += 1

        self.warm_start_count = loaded
        if loaded > 0:
            # Target epochs applies to NEW + warm-started or additional? Treat --epochs as NEW trials if warm-started
            self.total_epochs += loaded
            msg = (
                f"[Warm-Start] Loaded {loaded} in-bounds prior trial(s). "
                f"Best prior penalty: {self.best_penalty:.3f} ({self.best_params}). "
                f"Total target trials set to {self.total_epochs}."
            )
            print(msg, flush=True)
            self._append_log(msg)

    def _expire_stale_leases_locked(self):
        now = time.time()
        expired = [
            tid for tid, info in self.in_flight.items()
            if (now - info["updated_at"]) > self.lease_timeout
        ]
        for tid in expired:
            info = self.in_flight.pop(tid)
            self.pending_queue.insert(0, info["x"])
            msg = f"[Lease Expired] Trial {tid} on worker '{info['worker_id']}' timed out; re-queued."
            print(msg, flush=True)
            self._append_log(msg)

    def _propose_next_x(self, completed_snap: list[dict], in_flight_snap: list[dict], ask_seq: int) -> list[float]:
        existing_x = [c["x"] for c in completed_snap] + [inf["x"] for inf in in_flight_snap]

        with self.lock:
            if self.pending_queue:
                return self.pending_queue.pop(0)
            if len(completed_snap) < max(2, self.n_initial_points):
                for _ in range(20):
                    cand = [float(v) for v in self.init_sampler.ask()]
                    if all(_norm_dist(cand, ex) > 1e-3 for ex in existing_x):
                        return cand
                return [float(v) for v in self.init_sampler.ask()]

        # GP fit runs outside self.lock so /status and /progress never block
        n_init = min(self.n_initial_points, len(completed_snap))
        opt = Optimizer(
            self.space,
            base_estimator="GP",
            acq_func="gp_hedge",
            n_initial_points=n_init,
            random_state=self.seed + ask_seq,
        )
        opt.tell([c["x"] for c in completed_snap], [c["total_penalty"] for c in completed_snap])

        if in_flight_snap and opt.models:
            gp_model = opt.models[-1]
            for inf in in_flight_snap:
                x_trans = opt.space.transform([inf["x"]])
                y_hat = float(gp_model.predict(x_trans)[0])
                opt.tell(inf["x"], y_hat)

        candidates = opt.ask(n_points=4)
        for cand in candidates:
            cand_f = [float(v) for v in cand]
            if all(_norm_dist(cand_f, ex) > 1e-3 for ex in existing_x):
                return cand_f
        return [float(v) for v in candidates[0]]

    def handle_ask(self, payload: dict) -> dict:
        worker_id = str(payload.get("worker_id") or "unknown")
        with self.ask_lock:
            with self.lock:
                self._expire_stale_leases_locked()

                if len(self.completed) >= self.total_epochs:
                    self._maybe_write_final_summary_locked()
                    return {"done": True, "reason": "All target epochs completed."}

                if len(self.completed) + len(self.in_flight) >= self.total_epochs:
                    return {
                        "done": False,
                        "wait": True,
                        "retry_sec": 15.0,
                        "reason": "Remaining trial(s) already in flight on other worker(s); standing by.",
                    }

                self.ask_seq += 1
                ask_seq = self.ask_seq
                completed_snap = list(self.completed)
                in_flight_snap = list(self.in_flight.values())

            x = self._propose_next_x(completed_snap, in_flight_snap, ask_seq)

            with self.lock:
                trial_id = self.next_trial_id
                self.next_trial_id += 1
                now = time.time()
                params = _params_dict(x)
                self.in_flight[trial_id] = {
                    "trial": trial_id,
                    "worker_id": worker_id,
                    "x": x,
                    "params": params,
                    "stage": "starting (1d)",
                    "partial_stages": {},
                    "started_at": now,
                    "updated_at": now,
                }
                msg = (
                    f"[{datetime.now().strftime('%H:%M:%S')}] [ASK] Trial {trial_id}/{self.total_epochs} -> "
                    f"worker='{worker_id}' | {params}"
                )
                print(msg, flush=True)
                self._append_log(msg)
                return {
                    "done": False,
                    "wait": False,
                    "trial_id": trial_id,
                    "total_epochs": self.total_epochs,
                    "x": x,
                    "params": params,
                }

    def handle_progress(self, payload: dict) -> dict:
        trial_id = int(payload.get("trial_id", -1))
        with self.lock:
            if trial_id in self.in_flight:
                inf = self.in_flight[trial_id]
                inf["updated_at"] = time.time()
                if "stage" in payload:
                    inf["stage"] = str(payload["stage"])
                if "partial_stages" in payload and isinstance(payload["partial_stages"], dict):
                    inf["partial_stages"] = payload["partial_stages"]
        return {"ok": True}

    def handle_tell(self, payload: dict) -> dict:
        trial_id = int(payload["trial_id"])
        worker_id = str(payload.get("worker_id") or "unknown")
        x = [float(v) for v in payload["x"]]
        total_penalty = float(payload["total_penalty"])
        stages = payload.get("stages") or {}

        with self.lock:
            inf = self.in_flight.pop(trial_id, None)
            duration_s = round(time.time() - inf["started_at"], 1) if inf else 0.0
            params = _params_dict(x)

            # Never poison the GP with infrastructure boot failures (+15000); re-queue the point cleanly
            has_boot_fail = any(
                isinstance(stg, dict) and stg.get("boot_failed")
                for stg in stages.values()
            )
            if has_boot_fail:
                self.pending_queue.insert(0, x)
                msg = (
                    f"[{datetime.now().strftime('%H:%M:%S')}] [BOOT FAIL IGNORED] Trial {trial_id} on '{worker_id}' "
                    f"had a stage boot failure; discarded from GP and re-queued {params}."
                )
                print(msg, flush=True)
                self._append_log(msg)
                return {
                    "ok": True,
                    "discarded_boot_fail": True,
                    "completed_count": len(self.completed),
                    "total_epochs": self.total_epochs,
                    "best_penalty": round(self.best_penalty, 3) if math.isfinite(self.best_penalty) else None,
                    "best_params": self.best_params,
                    "is_new_best": False,
                }
            entry = {
                "trial": trial_id,
                "worker_id": worker_id,
                "warm_start": False,
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "x": x,
                "params": params,
                "stages": stages,
                "total_penalty": round(total_penalty, 3),
                "duration_s": duration_s,
            }
            self.completed.append(entry)

            is_new_best = total_penalty < self.best_penalty
            if is_new_best:
                self.best_penalty = total_penalty
                self.best_params = params
                self.best_trial = trial_id
                self.best_worker = worker_id

            lines = [
                f"\n[{datetime.now().strftime('%H:%M:%S')}] === Trial {trial_id} Finished on '{worker_id}' "
                f"({len(self.completed)}/{self.total_epochs} done, {duration_s:.0f}s) | {params} ==="
            ]
            for stg_key in ("1", "2", "3"):
                stg = stages.get(stg_key)
                if not stg:
                    continue
                if stg.get("boot_failed"):
                    lines.append(f"  [{stg_key}d] BOOT FAILED (+15000.0)")
                    continue
                for d in stg.get("drones", []):
                    reason_sfx = f" | {d['abort_reason']}" if d.get("abort_reason") else ""
                    lines.append(
                        f"  [{stg_key}d] drone{d['drone_id']}: status={d['status']} "
                        f"wps={d['wps_completed']}/{d['wps_total']} time={d['elapsed_s']:.2f}s "
                        f"clear={d['clearance_penalty']:.3f} fail={d['fail_penalty']:.1f} "
                        f"pen={d['total_penalty']:.3f}{reason_sfx}"
                    )
                lines.append(f"  --- {stg_key}-drone stage penalty: {stg['stage_penalty']:.3f} ---")
            lines.append(
                f"=== Trial {trial_id} Total: {total_penalty:.3f} | "
                f"Best So Far: {self.best_penalty:.3f} (Trial {self.best_trial} on '{self.best_worker}': {self.best_params}) ==="
            )
            block = "\n".join(lines)
            print(block, flush=True)
            self._append_log(block)
            self._append_jsonl({
                "type": "trial",
                **entry,
                "best_penalty_so_far": round(self.best_penalty, 3),
            })

            if len(self.completed) >= self.total_epochs and not self.in_flight:
                self._maybe_write_final_summary_locked()

            return {
                "ok": True,
                "completed_count": len(self.completed),
                "total_epochs": self.total_epochs,
                "best_penalty": round(self.best_penalty, 3),
                "best_params": self.best_params,
                "is_new_best": is_new_best,
            }

    def _maybe_write_final_summary_locked(self):
        if self.summary_written or not self.completed:
            return
        self.summary_written = True
        summary = (
            f"\n=== FINAL DISTRIBUTED BO SUMMARY ({len(self.completed)} trials) ===\n"
            f"Best Trial : #{self.best_trial} (worker: {self.best_worker})\n"
            f"Best Params: {self.best_params}\n"
            f"Min Penalty: {self.best_penalty:.4f}\n"
        )
        print(summary, flush=True)
        self._append_log(summary)
        self._append_jsonl({
            "type": "summary",
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "epochs": len(self.completed),
            "warm_start_count": self.warm_start_count,
            "best_trial": self.best_trial,
            "best_worker": self.best_worker,
            "best_params": self.best_params,
            "min_penalty": round(self.best_penalty, 4),
        })

    def get_status(self) -> dict:
        with self.lock:
            self._expire_stale_leases_locked()
            now = time.time()
            active = [
                {
                    "trial": inf["trial"],
                    "worker_id": inf["worker_id"],
                    "params": inf["params"],
                    "stage": inf["stage"],
                    "partial_stages": inf["partial_stages"],
                    "elapsed_s": round(now - inf["started_at"], 1),
                }
                for inf in sorted(self.in_flight.values(), key=lambda item: item["trial"])
            ]
            trials_compact = []
            for c in self.completed:
                stg_short = {}
                for k in ("1", "2", "3"):
                    s = (c.get("stages") or {}).get(k)
                    if not s:
                        continue
                    if s.get("boot_failed"):
                        stg_short[k] = {"pass": False, "pen": 15000.0}
                    else:
                        drones = s.get("drones") or []
                        all_pass = bool(drones) and all(d.get("status") == "success" for d in drones)
                        stg_short[k] = {"pass": all_pass, "pen": s.get("stage_penalty", 0.0)}
                trials_compact.append({
                    "trial": c["trial"],
                    "worker_id": c["worker_id"],
                    "warm_start": c.get("warm_start", False),
                    "params": c["params"],
                    "total_penalty": c["total_penalty"],
                    "duration_s": c.get("duration_s", 0.0),
                    "stages": stg_short,
                })

            return {
                "started_iso": self.started_iso,
                "uptime_s": round(now - self.started_at, 1),
                "total_epochs": self.total_epochs,
                "warm_start_count": self.warm_start_count,
                "completed_count": len(self.completed),
                "in_flight_count": len(self.in_flight),
                "done": len(self.completed) >= self.total_epochs and len(self.in_flight) == 0,
                "best_penalty": round(self.best_penalty, 4) if math.isfinite(self.best_penalty) else None,
                "best_params": self.best_params,
                "best_trial": self.best_trial,
                "best_worker": self.best_worker,
                "log_file": str(self.log_file),
                "jsonl_file": str(self.jsonl_file),
                "bounds": {name: [lo, hi] for name, (lo, hi) in zip(PARAM_NAMES, BOUNDS)},
                "in_flight": active,
                "trials": trials_compact,
            }


def make_handler(coordinator: BOCoordinator):
    class Handler(BaseHTTPRequestHandler):
        def _send_json(self, status: int, data: dict):
            body = json.dumps(data).encode("utf-8")
            try:
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            if self.path.startswith("/status") or self.path == "/":
                self._send_json(200, coordinator.get_status())
            else:
                self._send_json(404, {"error": "not_found"})

        def do_POST(self):
            try:
                payload = self._read_json()
                if self.path == "/ask":
                    self._send_json(200, coordinator.handle_ask(payload))
                elif self.path == "/tell":
                    self._send_json(200, coordinator.handle_tell(payload))
                elif self.path == "/progress":
                    self._send_json(200, coordinator.handle_progress(payload))
                else:
                    self._send_json(404, {"error": "not_found"})
            except Exception as exc:
                self._send_json(500, {"error": str(exc)})

        def log_message(self, fmt, *args):
            # Keep coordinator console clean; trial events are logged explicitly
            return

    return Handler


def _detect_local_ips() -> list[str]:
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127."):
                ips.add(ip)
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(ips)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port (default: 8765)")
    parser.add_argument("--epochs", type=int, default=29, help="Total BO trials to run (default: 29 = 4 warm-up + 25 BO epochs)")
    parser.add_argument("--initial-points", type=int, default=4, help="Initial warm-up points before GP (default: 4)")
    parser.add_argument("--seed", type=int, default=42, help="Random seed (default: 42)")
    parser.add_argument("--lease-timeout", type=float, default=2700.0, help="Worker lease timeout in seconds (default: 2700)")
    parser.add_argument("--log-dir", type=str, default=None, help="Directory for shared logs (default: ./bo_logs)")
    parser.add_argument("--prefix", type=str, default="bo_shared_test2",
                        help="Output log filename prefix (default: bo_shared_test2)")
    parser.add_argument("--warm-start", nargs="*", default=None, help="Optional prior .jsonl log file(s) to preload")
    args = parser.parse_args()

    coord = BOCoordinator(
        total_epochs=args.epochs,
        n_initial_points=args.initial_points,
        seed=args.seed,
        lease_timeout=args.lease_timeout,
        log_dir=args.log_dir,
        warm_start_files=args.warm_start,
        log_prefix=args.prefix,
    )

    server = ThreadingHTTPServer((args.host, args.port), make_handler(coord))
    ips = _detect_local_ips()
    print("=" * 74)
    print(f" BO Coordinator listening on {args.host}:{args.port}  (target new epochs: {args.epochs})")
    print(f" Shared Log  : {coord.log_file}")
    print(f" Shared JSONL: {coord.jsonl_file}")
    print("-" * 74)
    print(f" On THIS laptop (Worker 1):")
    print(f"   ros2 run drone_flight drone_flight_test --no-gui --worker http://127.0.0.1:{args.port}")
    print(f" On PARTNER laptop (Worker 2):  [after running expose_bo_port.ps1 in Windows Admin PS]")
    if ips:
        for ip in ips:
            wsl_note = "  # (WSL internal IP - use Windows Wi-Fi IP from ipconfig / expose_bo_port.ps1 instead!)" if ip.startswith("172.") else ""
            print(f"   ros2 run drone_flight drone_flight_test --no-gui --worker http://{ip}:{args.port}{wsl_note}")
    else:
        print(f"   ros2 run drone_flight drone_flight_test --no-gui --worker http://<WINDOWS_WIFI_IP>:{args.port}")
    print(f" Live Monitor (low-RAM TUI):")
    print(f"   python3 bo_monitor.py http://127.0.0.1:{args.port}")
    print("=" * 74, flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down BO Coordinator...", flush=True)
        with coord.lock:
            coord._maybe_write_final_summary_locked()
        server.server_close()


if __name__ == "__main__":
    main()
