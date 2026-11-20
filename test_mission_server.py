"""Local HTTP checks for mission_server.py. Run: python3 -m unittest test_mission_server"""
from __future__ import annotations

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
from time import monotonic, sleep
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from mission_server import make_server

SMALL = {"generations": 0, "population": 3, "development": ["nominal"],
         "development_seeds": [0], "validation": ["store-blocked"], "validation_seeds": [202]}


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.server = make_server(0, Path(self.temp.name))
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.jobs.stop()
        if self.server.jobs.worker_thread is not None:
            self.server.jobs.worker_thread.join(timeout=10)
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

    def terminal(self, run_id):
        deadline = monotonic() + 30
        while monotonic() < deadline:
            run = self.request("/api/runs/" + run_id)
            if run["status"] != "running":
                return run
            sleep(0.02)
        self.fail("Experiment did not finish")

    def test_meta_reports_identity_and_feature_7_defaults(self):
        meta = self.request("/api/meta")
        self.assertEqual(meta["token"], self.server.token)
        self.assertEqual(len(meta["epoch"]), 16)
        self.assertIsNone(meta["active"])
        self.assertEqual(meta["defaults"]["population"], 6)
        self.assertNotIn("unrecovered", meta["scenarios"])
        other = make_server(0, Path(self.temp.name))
        self.assertNotEqual(other.epoch, self.server.epoch)  # A restart is visible to the page.
        other.server_close()

    def test_launch_save_rank_and_continue(self):
        run_id = self.request("/api/runs", {"config": SMALL})["id"]
        done = self.terminal(run_id)
        self.assertEqual(done["status"], "complete")
        self.assertEqual(done["format"], "strategy-race-v1")
        self.assertEqual(done["served_epoch"], self.server.epoch)
        self.assertEqual(sorted(done["ranking"]), sorted(c["id"] for c in done["candidates"]))
        self.assertTrue(done["generation_replays"][0]["lanes"])
        listed = self.request("/api/runs")
        self.assertEqual(listed[0]["id"], run_id)
        self.assertTrue((Path(self.temp.name) / f"{run_id}.json").is_file())
        child = self.terminal(self.request("/api/runs", {"config": SMALL, "previous": run_id})["id"])
        self.assertEqual(child["parent_run"], done["run_id"])
        changed = {**SMALL, "switch_s": 1.0}
        self.assertEqual(self.status("/api/runs", {"config": changed, "previous": run_id}), 400)
        self.assertEqual(self.status("/api/runs", {"config": SMALL, "previous": "f" * 32}), 404)

    def test_proposals_are_checked_by_feature_7(self):
        proposal = {"settings": {"name": "Try nearest", "nearest_task_first": True}, "hypothesis": "<b>x</b>"}
        run_id = self.request("/api/runs", {"config": SMALL, "proposals": [proposal]})["id"]
        done = self.terminal(run_id)
        self.assertEqual(done["proposals"][0]["hypothesis"], "<b>x</b>")
        for bad in ([{"settings": {"code": "print(1)"}}], [proposal] * 4, "x",
                    [{"settings": {}, "hypothesis": "x" * 1001}]):
            self.assertEqual(self.status("/api/runs", {"config": SMALL, "proposals": bad}), 400)

    def test_stop_is_run_targeted_and_duplicate_launch_is_refused(self):
        run_id = self.request("/api/runs", {"config": {**SMALL, "generations": 10, "population": 12,
                                                         "development": ["nominal", "blocked", "offline"],
                                                         "development_seeds": [0, 101, 7, 9]}})["id"]
        self.assertEqual(self.status("/api/runs", {"config": SMALL}), 409)
        self.assertEqual(self.status("/api/stop", {"id": "0" * 32}), 409)
        self.assertEqual(self.status("/api/stop", {}), 400)
        answer = self.request("/api/stop", {"id": run_id})
        self.assertEqual(answer["status"], "stop requested")
        self.assertTrue(self.request("/api/meta")["active"]["stop_requested"])
        stopped = self.terminal(run_id)
        self.assertEqual(stopped["status"], "stopped")
        self.assertIn("current strategy is unchanged", stopped["stop_note"])
        self.assertTrue((Path(self.temp.name) / f"{run_id}.json").is_file())  # Partial run saved.
        self.assertEqual(self.status("/api/stop", {"id": run_id}), 409)

    def test_request_boundaries(self):
        for kwargs in ({"token": False}, {"origin": "https://untrusted.example"},
                       {"host": "evil.example"}):
            self.assertEqual(self.status("/api/runs", {"config": SMALL}, **kwargs), 403)
        self.assertEqual(self.status("/api/meta", host="evil.example:80"), 403)
        self.assertEqual(self.status("/api/runs", b"x" * 16385), 400)
        self.assertEqual(self.status("/api/runs", {"config": {"population": 999}}), 400)
        self.assertEqual(self.status("/api/runs", {"config": SMALL, "extra": 1}), 400)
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
