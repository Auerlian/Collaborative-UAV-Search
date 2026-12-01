"""Local HTTP checks for mission_server.py. Run: python3 -m unittest test_mission_server"""
from __future__ import annotations

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from mission_server import make_server

class ServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.server = make_server(0, Path(self.temp.name))
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def request(self, path, data=None, token=True, origin=None, host=None, raw=False):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Lab-Token"] = self.server.token
        if origin:
            headers["Origin"] = origin
        if host:
            headers["Host"] = host
        body = None if data is None else (data if isinstance(data, bytes) else json.dumps(data).encode())
        with urlopen(Request(self.url + path, data=body, headers=headers), timeout=5) as response:
            return response.read() if raw else json.load(response)

    def status(self, *args, **kwargs) -> int:
        try:
            self.request(*args, **kwargs)
        except HTTPError as error:
            return error.code
        return 200

    def test_saved_strategy_is_read_only(self):
        run_id = "ab" * 16
        path = Path(self.temp.name) / f"{run_id}.json"
        saved = {"format": "strategy-race-v1", "id": run_id, "status": "complete",
                 "candidates": [], "generation_replays": [{"generation": 0, "lanes": []}]}
        path.write_text(json.dumps(saved))
        self.assertEqual(self.request("/api/runs")[0]["id"], run_id)
        result = self.request(f"/api/runs/{run_id}")
        self.assertEqual(result["generation_replays"], saved["generation_replays"])
        self.assertEqual(self.status("/api/runs", {"config": {}}), 404)
        self.assertEqual(self.status("/api/evolution", {"config": {}}), 404)
        self.assertEqual(json.loads(path.read_text()), saved)

    def test_request_boundaries(self):
        for kwargs in ({"token": False}, {"origin": "https://untrusted.example"},
                       {"host": "evil.example"}):
            self.assertEqual(self.status("/api/runs", {"config": {}}, **kwargs), 403)
        self.assertEqual(self.status("/api/meta", host="evil.example:80"), 403)
        self.assertEqual(self.status("/api/runs", b"x" * 16385), 400)
        self.assertEqual(self.status("/api/runs", b"{not json"), 400)
        self.assertIn(self.status("/api/runs/../../etc/passwd"), (400, 404))
        self.assertEqual(self.status("/api/runs/ABC"), 400)
        self.assertEqual(self.status("/api/runs/" + "a" * 32), 404)
        self.assertEqual(self.status("/mission_server.py"), 404)
        with urlopen(Request(self.url + "/", method="HEAD"), timeout=5) as head:
            self.assertEqual(head.status, 200)
            self.assertEqual(head.read(), b"")
        with urlopen(self.url + "/", timeout=5) as page:
            self.assertIn("script-src 'self'", page.headers["Content-Security-Policy"])
            self.assertEqual(page.headers["X-Content-Type-Options"], "nosniff")
        self.assertEqual(self.status("/collaboration-features/AGENTS.md"), 404)

    def test_recording_files_are_name_checked(self):
        folder = Path(self.temp.name) / "recordings" / "demo"
        folder.mkdir(parents=True)
        (folder / "recording.json").write_text(json.dumps({"title": "<i>Demo</i>", "simulations": [{}],
                                                           "source_kind": "fixture"}))
        (folder / "cloud-1.xyz32").write_bytes(b"\0" * 12)
        (Path(self.temp.name) / "secret.json").write_text("{}")
        listed = self.request("/api/recordings")
        self.assertEqual(listed, [{"name": "demo", "title": "<i>Demo</i>", "source_kind": "fixture",
                                   "simulations": 1}])
        self.assertEqual(self.request("/recordings/demo/cloud-1.xyz32", raw=True), b"\0" * 12)
        for path in ("/recordings/demo/../secret.json", "/recordings/demo/%2e%2e%2fsecret.json",
                     "/recordings/Demo/recording.json", "/recordings/demo/recording.py",
                     "/recordings/demo", "/recordings/demo/a/b.json"):
            self.assertIn(self.status(path), (400, 404))


if __name__ == "__main__":
    unittest.main()


class LiveRouteTests(unittest.TestCase):
    """Mission Control's final mission: recorded live runs and badges (mission_live_feed.py writes the files)."""
    RUN = "mission-20261125T010444Z-abcdef"

    def setUp(self):
        self.temp = TemporaryDirectory()
        root = Path(self.temp.name)
        live = root / "missions" / self.RUN / "live"
        (live / "cams" / "drone1").mkdir(parents=True)
        (live / "octomap").mkdir()
        (live / "world.json").write_text(json.dumps({"drones": ["drone1"], "regions": []}))
        frames = [{"sim_t": 10.0, "targets": {"total": 3, "found_count": 1, "matched_count": 1}},
                  {"sim_t": 10.5, "targets": {"total": 3, "found_count": 2, "matched_count": 2}}]
        (live / "frames.jsonl").write_text("".join(json.dumps(f) + "\n" for f in frames))
        (live / "cams" / "drone1" / "10000.jpg").write_bytes(b"\xff\xd8jpeg")
        (live / "octomap" / "10000.json").write_text(json.dumps({"cells": [1, 2, 3], "step": 0.05}))
        (root / "missions" / self.RUN / "mission.json").write_text(json.dumps(
            {"run_id": self.RUN, "t": 500.0, "finished": True, "tasks": [{"status": "completed"}, {"status": "completed"}],
             "mission_control": {"incidents": []}}))
        self.server = make_server(0, root)
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def get(self, path):
        with urlopen(self.url + path, timeout=5) as response:
            return response.read()

    def code(self, path):
        try:
            self.get(path)
        except HTTPError as error:
            return error.code
        return 200

    def test_runs_have_readable_names_and_the_whole_log_is_served(self):
        mission = Path(self.temp.name) / "missions" / self.RUN / "mission.json"
        record = json.loads(mission.read_text())
        record["notes"] = [{"t": float(k), "note": f"drone1: step {k}"} for k in range(100)]
        record["mission_control"]["decisions"] = [{"t": 3.0, "uav": "drone1", "change": "revealed", "to": 2}]
        mission.write_text(json.dumps(record))
        later = "mission-20261125T020000Z-123456"
        (Path(self.temp.name) / "missions" / later / "live").mkdir(parents=True)
        (Path(self.temp.name) / "missions" / later / "live" / "frames.jsonl").write_text("{}\n")
        runs = {r["run"]: r for r in json.loads(self.get("/api/live/runs"))}
        self.assertEqual((runs[self.RUN]["name"], runs[later]["name"]), ("Mission 1", "Mission 2"))
        self.assertTrue(runs[self.RUN]["when"])
        log = json.loads(self.get(f"/api/live/log?run={self.RUN}"))
        self.assertEqual(len(log["notes"]), 100)                  # all of them, not the live state's last 12
        self.assertEqual(log["decisions"][0]["change"], "revealed")
        self.assertEqual(log["source"]["name"], "Mission 1")

    def test_a_recorded_run_is_listed_and_served(self):
        runs = json.loads(self.get("/api/live/runs"))
        self.assertEqual([r["run"] for r in runs], [self.RUN])
        self.assertEqual((runs[0]["searched"], runs[0]["rooms"], runs[0]["targets_found"]), (2, 2, 2))
        q = f"?run={self.RUN}"
        self.assertEqual(len(self.get(f"/api/live/frames{q}").splitlines()), 2)
        self.assertEqual(json.loads(self.get(f"/api/live/index{q}")), {"cams": {"drone1": [10000]}, "octomap": [10000], "explore": []})
        self.assertEqual(self.get(f"/api/live/cam/drone1{q}&ms=10000"), b"\xff\xd8jpeg")
        self.assertEqual(json.loads(self.get(f"/api/live/octomap{q}&ms=10000"))["cells"], [1, 2, 3])
        self.assertEqual(json.loads(self.get(f"/api/live/world{q}"))["drones"], ["drone1"])

    def test_live_names_are_checked_and_nothing_live_is_a_404(self):
        self.assertEqual(self.code("/api/live"), 404)                       # no Combined Mission launched
        self.assertEqual(self.code("/api/live/frames?run=../../etc"), 400)
        self.assertEqual(self.code(f"/api/live/cam/../x?run={self.RUN}"), 400)
        self.assertEqual(self.code(f"/api/live/cam/drone1?run={self.RUN}&ms=1e3"), 400)
        self.assertEqual(self.code(f"/api/live/cam/drone1?run={self.RUN}&ms=99"), 404)

    def test_badges_come_from_the_records(self):
        awards = json.loads(self.get("/api/achievements"))
        combined = {b["id"]: b["earned"] for b in awards["badges"]["combined"]}
        self.assertTrue(combined["combined-full"] and combined["combined-clean"] and combined["combined-speed"])
        self.assertTrue(combined["combined-found"])
        self.assertFalse(combined["combined-all"])                     # 2 of 3 targets
        self.assertFalse(combined["combined-first"])                   # no launch folders
        self.assertEqual(awards["best_mission"]["run"], self.RUN)

