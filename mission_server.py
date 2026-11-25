"""Loopback-only Mission Control server. Run from the repository root:

    python3 mission_server.py --open

It serves the Mission Control page, runs strategy experiments through
strategy_jobs.StrategyJobs (feature 7) and serves saved recordings. Mission and
optimisation decisions stay in the team's Python modules; this file only checks
requests and moves records. Nothing here talks to ROS, Gazebo or a real UAV.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import secrets
import shutil
import subprocess
from threading import Timer
from urllib.parse import urlsplit
import webbrowser

from mission_achievements import achievements, mission_results
from mission_launchers import DEMOS, LaunchError, LaunchManager, px4_grid_path, world_preview
from strategy_jobs import StrategyJobs
from fleet_jobs import FleetJobs, parse_config as parse_fleet_config
from strategy_race import GENES, SCENARIOS, parse_settings
from strategy_search import DIAGNOSTICS, FORMAT, MAX_PROPOSALS, RaceConfig, load_run, parse_config, rank

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "mission_runs"  # Saved experiments and recordings. Not committed.
MAX_REQUEST_BYTES = 16384
MAX_PAYLOAD_BYTES = 64 * 1024 * 1024
MAX_LISTED = 100
RUN_ID = re.compile(r"[0-9a-f]{32}")
DEMO_KEYS = {**{name: name for name in DEMOS}, "px4-goal": "px4:goal"}
SETUP_ID = re.compile(r"[0-9a-f]{16}")
RECORDING_NAME = re.compile(r"[a-z0-9][a-z0-9-]{0,63}")
PAYLOAD_NAME = re.compile(r"[a-z0-9][a-z0-9_-]{0,80}\.(json|jsonl|xyz32|png|jpg)")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".json": "application/json", ".jsonl": "application/x-ndjson",
         ".xyz32": "application/octet-stream", ".png": "image/png", ".jpg": "image/jpeg"}
# The only files the page may load from the checkout.
STATIC = {
    "/": "mission_dashboard.html",
    "/mission_dashboard.html": "mission_dashboard.html",
    "/dashboard_data.js": "dashboard_data.js",
    "/dashboard_map.js": "dashboard_map.js",
    "/dashboard_view.js": "dashboard_view.js",
    "/dashboard_home.js": "dashboard_home.js",
    "/dashboard_lab.js": "dashboard_lab.js",
    "/viewer_fixtures/recovery-demo.jsonl": "viewer_fixtures/recovery-demo.jsonl",
    "/viewer_fixtures/clearance-race-demo.json": "viewer_fixtures/clearance-race-demo.json",
}
PAGE_POLICY = ("default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
               "img-src 'self' blob: data:; connect-src 'self'; object-src 'none'; "
               "base-uri 'none'; frame-ancestors 'none'")


def run_summary(path: Path) -> dict | None:
    """A short description of one saved strategy-race-v1 run for the run list."""
    try:
        record = load_run(path)
    except (OSError, ValueError):
        return None
    config = record.get("config") or {}
    return {
        "id": record.get("id", path.stem),
        "run_id": record.get("run_id"),
        "status": record.get("status"),
        "saved": datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).isoformat(),
        "seed": config.get("seed"),
        "generations": len(record.get("generations") or []),
        "candidates": len(record.get("candidates") or []),
        "selected_from": record.get("selected_from"),
        "decision_summary": record.get("decision_summary"),
        "parent_run": record.get("parent_run"),
    }


def ranking(record: dict) -> list:
    """Candidate IDs in the feature-7 rank order, so the page never re-implements scoring."""
    candidates = [c for c in record.get("candidates") or [] if "development" in c]
    return [c["id"] for c in sorted(candidates, key=lambda c: (rank(c["development"]), c["id"]))]


def parse_start(request: object) -> tuple:
    """Check a start request: {config, proposals?, previous?}. Feature 7 checks the values."""
    if not isinstance(request, dict) or set(request) - {"config", "proposals", "previous"}:
        raise ValueError("Expected config, optional proposals and optional previous run ID")
    config = parse_config(request.get("config", {}))
    proposals = request.get("proposals", [])
    if not isinstance(proposals, list) or len(proposals) > MAX_PROPOSALS:
        raise ValueError(f"proposals must be a list of at most {MAX_PROPOSALS} items")
    checked = []
    for item in proposals:
        if not isinstance(item, dict) or set(item) - {"settings", "hypothesis"}:
            raise ValueError("Each proposal needs settings and an optional hypothesis")
        hypothesis = item.get("hypothesis", "")
        if not isinstance(hypothesis, str) or len(hypothesis) > 1000:
            raise ValueError("Proposal hypothesis must be text up to 1000 characters")
        checked.append((parse_settings(item.get("settings")), hypothesis))
    previous = request.get("previous")
    if previous is not None and (not isinstance(previous, str) or not RUN_ID.fullmatch(previous)):
        raise ValueError("previous must be a saved run ID")
    return config, checked, previous


class Handler(BaseHTTPRequestHandler):
    server_version = "MissionControl/1"

    def log_message(self, *_):
        pass

    def reply(self, code: int, body, kind: str = "application/json", extra: dict | None = None) -> None:
        raw = json.dumps(body, allow_nan=False).encode() if kind == "application/json" and not isinstance(body, bytes) else body
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        if self.command == "HEAD":
            return  # Same headers as GET, no body.
        try:
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def valid_host(self) -> bool:
        port = self.server.server_port
        return self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")

    def do_GET(self):
        if not self.valid_host():
            self.reply(403, {"error": "Loopback host required"})
            return
        path = urlsplit(self.path).path
        try:
            if path == "/api/meta":
                self.reply(200, self.server.meta())
            elif path == "/api/runs":
                self.reply(200, self.server.list_runs())
            elif path.startswith("/api/runs/"):
                self.reply(200, self.server.read_run(path[len("/api/runs/"):]))
            elif path == "/api/recordings":
                self.reply(200, self.server.list_recordings())
            elif path == "/api/demos":
                self.reply(200, self.server.launches.status())
            elif path == "/api/evolution":
                self.reply(200, self.server.fleet.list())
            elif path.startswith("/api/evolution/") and path.endswith("/replay"):
                query = parse_qs(urlsplit(self.path).query)
                run_id = path[len("/api/evolution/"):-len("/replay")]
                which = (query.get("plan") or ["best"])[0]
                seed = int((query.get("seed") or ["0"])[0])
                self.reply(200, self.server.fleet.replay(run_id, which, seed))
            elif path.startswith("/api/evolution/"):
                self.reply(200, self.server.fleet.read(path[len("/api/evolution/"):]))
            elif path == "/api/demos/px4/grid":
                self.reply(200, self.server.px4_grid())
            elif path.startswith("/api/demos/") and path.endswith("/log"):
                key = DEMO_KEYS.get(path[len("/api/demos/"):-len("/log")])
                if key is None:
                    raise FileNotFoundError(path)
                self.reply(200, self.server.launches.log(key, None))
            elif path == "/api/combined":
                self.reply(200, self.server.list_setups())
            elif path == "/api/achievements":
                self.reply(200, achievements(self.server.launches.runs))
            elif path == "/api/live/runs":
                self.reply(200, self.server.live_runs())
            elif path.startswith("/api/live"):
                self.send_live(path[len("/api/live"):], parse_qs(urlsplit(self.path).query))
            elif path.startswith("/recordings/"):
                self.send_payload(path[len("/recordings/"):])
            elif path in STATIC:
                name = STATIC[path]
                extra = {"Content-Security-Policy": PAGE_POLICY} if name.endswith(".html") else None
                self.reply(200, (ROOT / name).read_bytes(), TYPES[Path(name).suffix], extra)
            else:
                self.reply(404, {"error": "Not found"})
        except ValueError as error:
            self.reply(400, {"error": str(error)})
        except FileNotFoundError:
            self.reply(404, {"error": "Not found"})
        except RuntimeError as error:
            self.reply(409, {"error": str(error)})

    def send_payload(self, rest: str) -> None:
        """Serve one file from a recording folder. Names are checked; no paths are joined from input."""
        parts = rest.split("/")
        if len(parts) != 2 or not RECORDING_NAME.fullmatch(parts[0]) or not PAYLOAD_NAME.fullmatch(parts[1]):
            raise ValueError("Invalid recording file name")
        folder = self.server.recordings / parts[0]
        path = folder / parts[1]
        if path.parent != folder or not path.is_file():
            raise FileNotFoundError(rest)
        if path.stat().st_size > MAX_PAYLOAD_BYTES:
            self.reply(413, {"error": "Recording file is larger than the viewer limit"})
            return
        self.reply(200, path.read_bytes(), TYPES[path.suffix])

    def do_HEAD(self):
        # Desktop openers such as gio check the page with HEAD before opening the browser.
        self.do_GET()

    def do_POST(self):
        origin = self.headers.get("Origin")
        expected = f"http://{self.headers.get('Host')}"
        if (not self.valid_host() or self.headers.get("X-Lab-Token") != self.server.token
                or (origin is not None and origin != expected)):
            self.reply(403, {"error": "Use the local Mission Control page to control experiments"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_REQUEST_BYTES:
                raise ValueError(f"Request must be 1–{MAX_REQUEST_BYTES} bytes")
            request = json.loads(self.rfile.read(length))
            path = urlsplit(self.path).path
            if path == "/api/runs":
                config, proposals, previous = parse_start(request)
                run_id = self.server.jobs.start(config, proposals, previous)
                self.reply(202, {"id": run_id, "epoch": self.server.epoch})
            elif path == "/api/evolution":
                if not isinstance(request, dict) or set(request) - {"config"}:
                    raise ValueError("Expected a config object")
                run_id = self.server.fleet.start(parse_fleet_config(request.get("config", {})))
                self.reply(202, {"id": run_id})
            elif path == "/api/evolution/stop":
                self.server.fleet.stop()
                self.reply(202, {"status": "stopping"})
            elif path == "/api/stop":
                self.reply(202, self.server.stop(request))
            elif path == "/api/world/preview":
                self.reply(200, world_preview(request.get("options", {}) if isinstance(request, dict) else None))
            elif path.startswith("/api/demos/") and path.count("/") == 4:
                _, _, _, demo, verb = path.split("/")
                if demo not in DEMOS or verb not in ("start", "stop"):
                    raise FileNotFoundError(path)
                if verb == "stop":
                    if not isinstance(request, dict) or set(request) - {"goal", "action"}:
                        raise ValueError("Expected an optional action or goal flag")
                    action = request.get("action")
                    if action is not None and action not in DEMOS[demo]["actions"]:
                        raise ValueError("Unknown action")
                    key = "px4:goal" if demo == "px4" and request.get("goal") is True else demo
                    self.reply(202, self.server.launches.stop(key, action))
                else:
                    if not isinstance(request, dict) or set(request) - {"action", "options"} or not isinstance(request.get("action"), str):
                        raise ValueError("Expected action and options")
                    self.reply(202, self.server.launches.start(demo, request["action"], request.get("options", {})))
            else:
                self.reply(404, {"error": "Not found"})
        except (ValueError, TypeError, KeyError) as error:
            self.reply(400, {"error": str(error)})
        except FileNotFoundError:
            self.reply(404, {"error": "Previous run not found"})
        except RuntimeError as error:
            self.reply(409, {"error": str(error)})


class MissionServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port: int, directory: Path):
        super().__init__(("127.0.0.1", port), Handler)
        self.token = secrets.token_urlsafe(32)
        self.epoch = secrets.token_hex(8)  # Changes on every server start, so the page notices a restart.
        self.jobs = StrategyJobs(directory)
        self.fleet = FleetJobs(directory / "evolution")  # James: evolved roles, tasks and risk profiles
        self.recordings = directory / "recordings"
        self.stop_requested = set()
        self.launches = LaunchManager(directory)

    def active(self) -> dict | None:
        with self.jobs.lock:
            current = self.jobs.current
            if current is None:
                return None
            return {"id": current["id"], "status": current["status"],
                    "stop_requested": current["id"] in self.stop_requested}

    def meta(self) -> dict:
        return {
            "server": "mission_server", "token": self.token, "epoch": self.epoch,
            "active": self.active(), "defaults": asdict(RaceConfig()),
            "scenarios": [name for name in SCENARIOS if name not in DIAGNOSTICS],
            "genes": {key: list(values) for key, values in GENES.items()},
            "max_proposals": MAX_PROPOSALS, "format": FORMAT,
        }

    def list_runs(self) -> list:
        paths = sorted(self.jobs.directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
        summaries = (run_summary(path) for path in paths if RUN_ID.fullmatch(path.stem))
        return [summary for summary in summaries if summary][:MAX_LISTED]

    def read_run(self, run_id: str) -> dict:
        if not RUN_ID.fullmatch(run_id):
            raise ValueError("Invalid run ID")
        record = self.jobs.read(run_id)
        record["ranking"] = ranking(record)
        record["served_epoch"] = self.epoch
        record["stop_requested"] = run_id in self.stop_requested
        return record

    def stop(self, request: object) -> dict:
        """Stop the named running experiment. This cancels a Python job, not a UAV mission."""
        if not isinstance(request, dict) or set(request) != {"id"} or not isinstance(request["id"], str):
            raise ValueError("Expected the ID of the running experiment")
        active = self.active()
        if active is None or active["id"] != request["id"] or active["status"] != "running":
            raise RuntimeError("That experiment is not running on this server")
        self.stop_requested.add(request["id"])
        self.jobs.stop()
        return {"id": request["id"], "status": "stop requested", "epoch": self.epoch}

    def list_setups(self) -> list:
        """Saved combined-mission setups (resolved world seed, settings and fleet)."""
        folder = self.jobs.directory / "combined"
        found = []
        paths = sorted(folder.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True) if folder.is_dir() else []
        for path in paths[:MAX_LISTED]:
            if SETUP_ID.fullmatch(path.stem):
                try:
                    found.append(json.loads(path.read_text(encoding="utf-8")))
                except (OSError, ValueError):
                    continue
        return found

    def list_recordings(self) -> list:
        found = []
        if not self.recordings.is_dir():
            return found
        for folder in sorted(self.recordings.iterdir())[:MAX_LISTED]:
            manifest = folder / "recording.json"
            if not RECORDING_NAME.fullmatch(folder.name) or not manifest.is_file():
                continue
            try:
                data = json.loads(manifest.read_text(encoding="utf-8"))
                found.append({"name": folder.name, "title": str(data.get("title", folder.name))[:200],
                              "source_kind": str(data.get("source_kind", "unknown"))[:40],
                              "simulations": len(data.get("simulations") or [])})
            except (OSError, ValueError, AttributeError):
                found.append({"name": folder.name, "title": folder.name, "source_kind": "unreadable",
                              "simulations": 0})
        return found


def make_server(port: int = 8765, directory: Path = RUNS) -> MissionServer:
    return MissionServer(port, directory)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", help="Open the page in the default browser")
    parser.add_argument("--runs", type=Path, default=RUNS, help="Folder for saved runs and recordings")
    parser.add_argument("--no-fixture", action="store_true",
                        help="Do not create the labelled viewer fixture recording")
    args = parser.parse_args()
    try:
        server = make_server(args.port, args.runs)
    except OSError as error:
        parser.exit(1, f"Could not start Mission Control: {error}. Try --port 8766.\n")
    if not args.no_fixture:
        from viewer_fixture import ensure_fixture
        print(f"Labelled viewer fixture (synthetic, not live): {ensure_fixture(server.recordings)}", flush=True)
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"Mission Control running at {url}\nRuns saved in {server.jobs.directory}\nCtrl+C to stop.",
          flush=True)
    if args.open:
        # Give the HTTP server a moment to enter its request loop before the
        # desktop opener probes the URL (some openers issue a HEAD request).
        def open_browser() -> None:
            try:
                for browser in ("firefox", "chromium", "chromium-browser", "google-chrome", "brave-browser"):
                    executable = shutil.which(browser)
                    if executable:
                        subprocess.Popen([executable, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                        return
                gio = shutil.which("gio")
                if gio:
                    subprocess.run([gio, "open", url], check=True, capture_output=True, text=True, timeout=8)
                    return
                opened = webbrowser.open_new_tab(url)
            except Exception as error:
                detail = getattr(error, "stderr", None) or str(error)
                print(f"Could not open a browser automatically: {detail.strip()}\nOpen {url} manually.", flush=True)
                return
            if not opened:
                print(f"Could not find a browser to open automatically. Open {url} manually.", flush=True)

        Timer(0.5, open_browser).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Stopping demos started from Mission Control...", flush=True)
        server.launches.stop_all()
        server.jobs.stop()
        if server.jobs.worker_thread is not None:
            server.jobs.worker_thread.join(timeout=10)
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
