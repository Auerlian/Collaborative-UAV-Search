"""Browser journeys for Mission Control. Run: python3 -m unittest test_dashboard_browser

Needs the optional Playwright package with Chromium (pip install playwright;
playwright install chromium). The tests are skipped when it is missing. They use
the labelled viewer fixture and the feature-7 mock races; no ROS or Gazebo.
"""
from __future__ import annotations

import json
from pathlib import Path
import shutil
import socket
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest

from mission_server import MissionServer
from viewer_fixture import write_fixture

try:
    from playwright.sync_api import sync_playwright
except ImportError:  # pragma: no cover - optional tool
    sync_playwright = None

ROOT = Path(__file__).resolve().parent
GL_ARGS = ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
SMALL = {"generations": 2, "population": 4}
LONG = {"generations": 10, "population": 12, "development": ["nominal", "blocked", "offline"],
        "development_seeds": [0, 101, 7, 9]}


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@unittest.skipIf(sync_playwright is None, "Playwright is not installed")
class BrowserJourneys(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.runs = Path(cls.temp.name)
        write_fixture(cls.runs / "recordings")
        cls.port = free_port()
        cls.start_server()
        cls.pw = sync_playwright().start()
        try:
            cls.browser = cls.pw.chromium.launch(args=GL_ARGS)
        except Exception as error:  # Browser binaries not installed.
            cls.pw.stop()
            cls.stop_server()
            raise unittest.SkipTest(f"Chromium unavailable: {error}")

    @classmethod
    def tearDownClass(cls):
        cls.browser.close()
        cls.pw.stop()
        cls.stop_server()
        cls.temp.cleanup()

    @classmethod
    def start_server(cls):
        cls.server = MissionServer(cls.port, cls.runs)
        cls.thread = Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def stop_server(cls):
        cls.server.jobs.stop()
        if cls.server.jobs.worker_thread is not None:
            cls.server.jobs.worker_thread.join(timeout=10)
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join()

    def setUp(self):
        # Test-only: Playwright's evaluate needs eval, which the page's CSP blocks. The CSP header is checked in test_mission_server.
        self.page = self.browser.new_page(viewport={"width": 1400, "height": 900}, bypass_csp=True)
        self.errors = []
        self.allowed = ()
        self.page.on("pageerror", lambda error: self.errors.append(str(error)))
        self.page.on("console", lambda m: self.errors.append(m.text) if m.type == "error" and "favicon" not in m.text else None)

    def tearDown(self):
        self.page.close()
        self.assertEqual([e for e in self.errors if not any(a in e for a in self.allowed)], [], "browser console errors")

    # ---------- helpers ----------
    @property
    def base(self) -> str:
        return f"http://127.0.0.1:{self.port}/"

    def open(self, query: str = "", route: str = ""):
        self.page.goto(self.base + query + route)
        self.page.wait_for_function("window.MCApp && document.getElementById('connection').textContent.length > 0")
        if query:
            self.page.wait_for_function("MCApp.state.dataset !== null")
        self.page.wait_for_timeout(200)

    def go(self, route: str):
        self.page.evaluate("(r) => { location.hash = r; }", route)
        self.page.wait_for_timeout(150)

    def seek(self, t: float):
        self.page.evaluate("(t) => MCApp.setTime(t, false)", t)
        self.page.wait_for_timeout(150)

    def view_text(self) -> str:
        return self.page.inner_text("#view")

    def start_run(self, config: dict) -> str:
        return self.page.evaluate("""async (config) => {
          const r = await fetch('/api/runs', {method: 'POST', headers: {'Content-Type': 'application/json', 'X-Lab-Token': MCLab.token},
            body: JSON.stringify({config})}); return (await r.json()).id; }""", config)

    def wait_run(self, run_id: str, status: str = "complete"):
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            if self.server.jobs.current and self.server.jobs.current["id"] == run_id and self.server.jobs.current["status"] == status:
                return
            time.sleep(0.05)
        self.fail(f"run {run_id} did not reach {status}")

    # ---------- journeys ----------
    def test_all_simulations_switcher_and_return(self):
        self.open("?recording=fixture-four-room")
        cards = self.page.locator("article.card")
        self.assertEqual(cards.count(), 3)
        self.assertIn("each simulation keeps its own clock", self.view_text())
        self.assertIn("Fixture recording", self.page.inner_text("#source-badge"))
        for index, label in enumerate(["Teammate handoff", "Contact loss and abort", "Blocked doorway race"]):
            cards.nth(index).get_by_text("Open simulation").click()
            self.page.wait_for_timeout(150)
            self.assertIn(label, self.page.inner_text("#crumbs"))
            self.assertEqual(self.page.inner_text("#sim-switch-label"), label)
            self.page.click("#back-all")
            self.page.wait_for_timeout(150)
        # Switcher keeps the current area and lists every lane plus All simulations.
        self.go("#/s/handoff/risks")
        self.page.click("#sim-switch")
        items = self.page.locator("#sim-menu button")
        self.assertEqual(items.count(), 4)
        self.assertEqual(self.page.evaluate("document.activeElement.textContent.includes('Teammate handoff')"), True)
        self.page.keyboard.press("ArrowDown")
        self.page.keyboard.press("Enter")
        self.page.wait_for_timeout(150)
        self.assertTrue(self.page.url.endswith("#/s/offline/risks"))
        self.page.keyboard.press("Escape")
        self.page.click("#sim-switch")
        self.page.locator("#sim-menu button").first.click()
        self.page.wait_for_timeout(150)
        self.assertTrue(self.page.url.endswith("#/all"))

    def test_independent_clocks_and_same_named_uavs(self):
        self.open("?recording=fixture-four-room", "#/s/offline/uav/uav-1/status")
        self.seek(4.0)
        offline = self.view_text()
        self.assertIn("contact lost", offline)
        self.assertIn("4.0 s", self.page.inner_text("#clock"))
        # The same UAV name in another simulation is a different record with its own clock.
        self.go("#/s/handoff/uav/uav-1/status")
        handoff = self.view_text()
        self.assertIn("uav-1 · Teammate handoff", handoff)
        self.assertNotIn("contact lost", handoff)
        self.assertIn("7.5 s", self.page.inner_text("#clock"))  # Handoff still at its own end time.
        self.go("#/s/offline/uav/uav-1/status")
        self.assertIn("4.0 s", self.page.inner_text("#clock"))  # Offline kept its own replay time.
        # A UAV that does not exist in the simulation is shown as unavailable.
        self.go("#/s/handoff/uav/uav-9/status")
        self.assertIn("UAV unavailable", self.view_text())
        self.go("#/s/nope/overview")
        self.assertIn("Simulation unavailable", self.view_text())

    def test_replay_rewind_across_restriction(self):
        self.open("?recording=fixture-four-room", "#/s/race-blocked/risks")
        self.seek(5.0)
        text = self.view_text()
        self.assertIn("1 active", text)
        self.assertIn("door-gallery", text)
        markers = self.page.evaluate("MCApp.map.sceneLines().filter(l => l.label).map(l => l.label)")
        self.assertEqual(markers, ["Restriction · door-gallery"])
        self.seek(12.0)
        self.assertIn("0 active", self.view_text())
        self.page.click("text=All")
        self.go("#/s/race-blocked/risks/blocked_doorway:mock-mapping:world:door-gallery")
        detail = self.view_text()
        self.assertIn("mock doorway cells free", detail)
        self.assertIn("does not clear or change it", detail)
        self.seek(1.0)  # Rewind before the report.
        self.assertIn("Not recorded by this time", self.view_text())
        self.seek(3.0)
        self.assertIn("Clearance not recorded", self.view_text())
        # Rewinding also rebuilds the fleet and task state, not only a cursor.
        self.go("#/s/race-blocked/tasks/frontier-gallery")
        self.assertIn("cancellation requested", self.view_text().lower())

    def test_cameras_wall_stale_unavailable_and_unrecorded(self):
        self.open("?recording=fixture-four-room", "#/s/handoff/cameras")
        text = self.view_text()
        self.assertIn("Stale · last frame 4.0 s", text)
        self.assertIn("Camera unavailable", text)
        self.assertIn("Fixture frames", text)
        self.assertEqual(self.page.locator(".camera-frame img").count(), 2)
        self.page.locator("a:has-text('Open camera')").first.click()
        self.page.wait_for_timeout(200)
        self.assertTrue(self.page.url.endswith("#/s/handoff/uav/uav-1/camera"))
        self.seek(2.2)
        camera = self.view_text()
        self.assertIn("2.0 s (simulation:collab-handoff)", camera)  # Nearest earlier frame and its own time.
        self.assertIn("frustum shown", camera)
        self.page.click("text=Camera wall")
        self.assertTrue(self.page.url.endswith("#/s/handoff/cameras"))
        self.go("#/s/handoff/uav/uav-2/camera")
        self.assertIn("not supplied (no calibration)", self.view_text())
        self.go("#/s/offline/cameras")
        self.seek(4.5)
        offline = self.view_text()
        self.assertIn("Camera frames not recorded", offline)
        self.assertIn("Stale · last frame 2.0 s", offline)  # uav-1 sends no frames during its contact gap.

    def test_missing_transform_and_sources(self):
        self.open("?recording=fixture-four-room", "#/s/offline/sources")
        self.seek(8.0)
        self.page.click("#view button:has-text('uav-3')")
        text = self.view_text()
        self.assertIn("Transform to map missing", text)
        self.assertIn("No transform map <- drone3/odom", text)
        self.assertIn("Sources for Viewer fixture", text)
        self.go("#/s/offline/map")
        self.page.wait_for_timeout(300)
        drawn = self.page.evaluate("MCApp.map.markers.map(m => m.uav).sort()")
        self.assertEqual(drawn, ["uav-1", "uav-2"])  # uav-3 stays in the fleet list only.
        self.assertIn("Shared pose unavailable", self.view_text())
        self.go("#/s/offline/fleet")
        self.assertEqual(self.page.locator("#view tbody tr").count(), 3)

    def test_map_controls_follow_layers_and_budget(self):
        self.open("?recording=fixture-four-room", "#/s/handoff/uav/uav-2/status")
        self.page.wait_for_function("MCApp.map.cloudInfo && MCApp.map.cloudInfo.state === 'ready'")
        self.page.click("text=Follow selected UAV")
        self.page.wait_for_timeout(100)
        target = self.page.evaluate("MCApp.map.camera.target")
        pose = self.page.evaluate("MCData.poseAt(MCApp.currentSim(), 'uav-2', 7.5).sample.shared.position")
        self.assertEqual([round(v, 2) for v in target], [round(v, 2) for v in pose])
        self.page.focus(".map-stage")
        self.page.keyboard.press("ArrowLeft")  # Manual orbit releases follow.
        self.assertFalse(self.page.evaluate("MCApp.map.follow"))
        self.page.keyboard.press("t")
        self.assertTrue(self.page.evaluate("MCApp.map.camera.top"))
        self.page.click("button:has-text('Fit view')")
        self.assertFalse(self.page.evaluate("MCApp.map.camera.top"))
        total = self.page.evaluate("MCApp.map.cloudInfo.total")
        self.page.click("button:has-text('Layers')")
        self.page.select_option(".layers select", "50000")
        self.page.check("text=Hide points above cut")
        self.page.keyboard.press("Escape")
        self.assertEqual(self.page.evaluate("MCApp.map.cloudInfo.total"), total)  # Source unchanged.
        self.go("#/s/handoff/map")
        self.assertIn("uav-2", self.view_text())  # Selection kept across areas.
        self.page.click("button:has-text('Layers')")
        self.assertTrue(self.page.is_enabled(".layers label:has-text('2D occupancy grid') input"))
        self.page.check(".layers label:has-text('2D occupancy grid') input")
        self.page.check(".layers label:has-text('Registered images') input")
        self.page.wait_for_timeout(300)
        foot = self.page.inner_text(".map-foot")
        self.assertIn("Occupancy grid · 0.2 m cells", foot)
        self.assertIn("Registered image reg-2 hidden: calibration, pose time matching the frame", foot)
        self.go("#/s/race-blocked/map")
        self.page.click("button:has-text('Layers')")
        self.assertFalse(self.page.is_enabled(".layers label:has-text('Registered images') input"))
        # Corrected path history: revision 1 before 12 s, revision 2 after.
        self.seek(5.0)
        self.assertEqual(self.page.evaluate("MCData.pathsAt(MCApp.currentSim(), 5)[0].revision"), 1)
        self.assertEqual(self.page.evaluate("MCData.pathsAt(MCApp.currentSim(), 13)[0].revision"), 2)

    def test_waiting_for_first_map(self):
        self.open("?recording=fixture-four-room", "#/s/handoff/map")
        self.seek(0.4)
        text = self.page.inner_text(".mapview")
        self.assertIn("Waiting for LiDAR map", text)
        self.assertEqual(self.page.evaluate("MCApp.map.markers.length"), 0)
        self.assertIn("Pose not received yet", self.view_text())

    def test_malformed_and_unsafe_imports(self):
        self.open("?recording=fixture-four-room", "#/s/handoff/overview")
        bad = self.runs / "trial-export.json"
        bad.write_text(json.dumps({"format": "other"}))
        self.go("#/all")
        self.page.set_input_files("#import-file", str(bad))
        self.page.wait_for_selector("[data-banner=import]")
        banner = self.page.inner_text("[data-banner=import]")
        self.assertIn("Unsupported recording format", banner)
        self.assertIn("trial-export.json", banner)
        self.page.click("text=Keep current view")
        self.assertIn("Viewer fixture", self.page.inner_text("#data-title"))  # Previous valid data kept.
        broken = self.runs / "broken.jsonl"
        broken.write_text('{"event": "mission_started", "time_s": 0}\n{not json\n')
        self.page.set_input_files("#import-file", str(broken))
        self.page.wait_for_selector("[data-banner=import]")
        self.assertIn("Malformed", self.page.inner_text("[data-banner=import]"))
        hostile = self.runs / "hostile.jsonl"
        name = '<img src=x onerror="window.hacked=1">'
        start = {"event": "mission_started", "time_s": 0, "run": name, "uavs": [name], "rooms": {"a": []},
                 "points": {"a": [0, 0]}, "objective": "<script>window.hacked=2</script>", "scenario": "s", "strategy": "x", "map": "m"}
        hostile.write_text(json.dumps(start) + "\n" + json.dumps({"event": "assignment_applied", "time_s": 1, "uav": name,
                                                                    "role": "<b>bold</b>", "behaviour": "b"}) + "\n")
        self.page.set_input_files("#import-file", str(hostile))
        self.page.wait_for_function("MCApp.state.dataset && MCApp.state.dataset.kind === 'legacy-trace'")
        self.go("#/s/trace/fleet")
        self.assertIn(name, self.view_text())
        self.assertIn("<b>bold</b>", self.view_text())
        self.assertEqual(self.page.evaluate("document.querySelectorAll('#view img, #view b, #view script').length"), 0)
        self.assertIsNone(self.page.evaluate("window.hacked"))
        too_big = self.page.evaluate("() => { try { MCData.parseImport('x.json', ' '.repeat(50 * 1024 * 1024 + 1)); } catch (e) { return e.issue; } }")
        self.assertEqual(too_big, "Recording too large")

    def test_missing_recorded_media(self):
        self.allowed = ("status of 404",)  # The deleted payloads are expected to be missing.
        copy = self.runs / "recordings" / "missing-media"
        shutil.copytree(self.runs / "recordings" / "fixture-four-room", copy)
        for frame in copy.glob("cam-handoff-uav-1-*.png"):
            frame.unlink()
        (copy / "cloud-r2.xyz32").unlink()
        self.open("?recording=missing-media", "#/s/handoff/uav/uav-1/camera")
        self.page.wait_for_selector("text=Recorded frame missing")
        self.go("#/s/handoff/map")
        self.page.wait_for_selector("text=Map payload unavailable")
        self.go("#/s/handoff/events")
        self.assertIn("mission closed", self.view_text())  # Event replay still works.

    def test_late_response_cannot_replace_selection(self):
        self.open()
        first = self.start_run({"generations": 0, "population": 3})
        self.wait_run(first)
        second = self.start_run({"generations": 0, "population": 3, "seed": 9})
        self.wait_run(second)
        self.page.route(f"**/api/runs/{first}", lambda route: (time.sleep(1.2), route.continue_()))
        self.page.evaluate("(id) => { MCLab.openSaved(id); }", first)
        self.page.wait_for_timeout(100)
        self.page.evaluate("(id) => MCLab.openSaved(id)", second)
        self.page.wait_for_timeout(1800)
        self.assertEqual(self.page.evaluate("MCApp.state.dataset.runId"), second)
        self.page.unroute(f"**/api/runs/{first}")

    def test_live_job_generation_switch_stop_and_partial_save(self):
        self.open()
        run_id = self.start_run(SMALL)
        self.page.evaluate("(id) => MCLab.openSaved(id)", run_id)
        self.wait_run(run_id)
        self.page.wait_for_function("MCApp.state.dataset.record.status === 'complete'", timeout=20000)
        self.assertIn("Experiment complete", self.page.inner_text("#job-chip"))
        self.go("#/s/g2-leader/uav/uav-1/status")
        self.page.select_option("#generation", "1")
        self.page.wait_for_timeout(300)
        self.assertTrue(self.page.url.endswith("#/s/g1-leader/uav/uav-1/status"))  # Same lane, new generation.
        self.go("#/opt")
        opt = self.view_text()
        self.assertIn("Order from the feature-7 rank function", opt)
        self.assertIn("Recorded decision", opt)
        # Long job: stop is pending, duplicate launch is refused, partial run is saved.
        long_id = self.start_run(LONG)
        self.page.evaluate("(id) => MCLab.openSaved(id)", long_id)
        self.page.wait_for_selector("#stop-experiment:not([hidden])", timeout=10000)
        self.page.click("#stop-experiment")
        self.assertTrue(self.page.is_disabled("#stop-experiment"))
        self.assertIn("not a mission abort", self.page.inner_text("[data-banner=stopping]"))
        self.wait_run(long_id, "stopped")
        self.page.wait_for_selector("[data-banner=stopped]", timeout=10000)
        self.assertIn("no UAV mission abort was sent", self.page.inner_text("[data-banner=stopped]"))
        self.assertIn("partial run saved", self.page.inner_text("#job-chip"))
        self.assertTrue((self.runs / f"{long_id}.json").is_file())

    def test_server_loss_and_restart(self):
        self.allowed = ("ERR_CONNECTION_REFUSED", "ERR_EMPTY_RESPONSE", "status of 404")
        self.open("?recording=fixture-four-room", "#/s/handoff/overview")
        run_id = self.start_run(LONG)
        self.page.evaluate("(id) => MCLab.track(id, false)", run_id)
        self.page.wait_for_selector("#stop-experiment:not([hidden])", timeout=10000)
        type(self).stop_server()
        self.page.wait_for_selector("[data-banner=interrupted]", timeout=10000)
        self.assertIn("Server interrupted", self.page.inner_text("#connection"))
        self.assertIn("Job status unknown", self.page.inner_text("#job-chip"))
        self.assertTrue(self.page.is_hidden("#stop-experiment"))
        self.assertIn("Teammate handoff", self.view_text())  # Last valid view kept.
        (self.runs / f"{run_id}.json").unlink(missing_ok=True)  # The stopped job's save, as if it never happened.
        type(self).start_server()
        self.page.wait_for_selector("[data-banner=restart]", timeout=10000)
        self.assertIn("not on the restarted server", self.page.inner_text("[data-banner=restart]"))
        self.assertIn("Server connected", self.page.inner_text("#connection"))
        self.assertIn("lost", self.page.inner_text("#job-chip"))

    def test_lifecycle_states(self):
        self.open("?recording=fixture-four-room", "#/s/handoff/overview")
        self.seek(7.2)
        closing = self.view_text()
        self.assertIn("Mission closing · Complete requested at 7 s", closing)
        self.assertIn("No acknowledgement yet", closing)
        self.seek(7.5)
        self.assertIn("Mission completed", self.view_text())
        self.go("#/s/offline/overview")
        offline = self.view_text()
        self.assertIn("Closeout timed out", offline)
        self.assertIn("uav-3", offline)
        self.go("#/s/handoff/targets/target-1")
        target = self.view_text()
        self.assertIn("Reporter uav-1", target)
        self.assertIn("Verifier uav-2", target)
        self.go("#/s/offline/targets")
        self.assertIn("unresolved", self.view_text())

    def test_legacy_files_and_schematic(self):
        self.open(route="#/all")
        self.page.click("text=Recovery trace (JSONL)")
        self.page.wait_for_function("MCApp.state.dataset && MCApp.state.dataset.kind === 'legacy-trace'")
        self.go("#/s/trace/map")
        self.assertIn("3D Map", self.view_text())
        self.assertIn("Legacy schematic", self.page.inner_text(".map-foot"))
        self.seek(0.5)
        self.assertIn("frontier-gallery · assigned", self.view_text())  # Rewind rebuilds the legacy fleet.
        self.go("#/all")
        self.page.click("text=Clearance race (JSON)")
        self.page.wait_for_function("MCApp.state.dataset && MCApp.state.dataset.kind === 'legacy-race'")
        self.assertEqual(self.page.locator("article.card").count(), 3)
        self.go("#/opt")
        self.assertIn("Development leaderboard", self.view_text())

    def test_live_trace_follows_source_clock(self):
        folder = self.runs / "recordings" / "live-trace"
        folder.mkdir(exist_ok=True)
        lines = (ROOT / "viewer_fixtures" / "recovery-demo.jsonl").read_text().splitlines()
        trace = folder / "trace.jsonl"
        trace.write_text("\n".join(lines[:10]) + "\n" + lines[10][:20])  # Ends in a half-written line.
        self.open("?trace=/recordings/live-trace/trace.jsonl")
        self.go("#/s/trace/events")
        first_end = self.page.evaluate("MCApp.state.dataset.simulations[0].end")
        self.assertIn("Live trace", self.page.inner_text("#source-badge"))
        trace.write_text("\n".join(lines) + "\n")
        self.page.wait_for_function(f"MCApp.state.dataset.simulations[0].end > {first_end}", timeout=5000)
        end = self.page.evaluate("MCApp.state.dataset.simulations[0].end")
        self.assertIn(f"{end:.1f} s", self.page.inner_text("#clock"))  # Live clock follows the newest event.
        self.seek(1.0)
        self.assertTrue(self.page.is_visible("#return-live"))
        self.page.wait_for_timeout(1200)
        self.assertIn("1.0 s", self.page.inner_text("#clock"))  # Seeking back is not overridden by updates.
        self.page.click("#return-live")
        self.assertIn(f"{end:.1f} s", self.page.inner_text("#clock"))
        self.page.goto(self.base + "?trace=https://example.com/trace.jsonl")
        self.page.wait_for_selector("[data-banner=import]")
        self.assertIn("must be served by this Mission Control server", self.page.inner_text("[data-banner=import]"))

    def test_export_current_run(self):
        self.open()
        run_id = self.start_run({"generations": 0, "population": 3})
        self.wait_run(run_id)
        self.page.evaluate("(id) => MCLab.openSaved(id)", run_id)
        self.page.wait_for_function("MCApp.state.dataset && MCApp.state.dataset.runId !== null")
        with self.page.expect_download() as info:
            self.page.click("text=Export current data")
        exported = json.loads(Path(info.value.path()).read_text())
        saved = json.loads((self.runs / f"{run_id}.json").read_text())
        self.assertEqual(exported, saved)  # Viewer-only fields are not added to the export.
        path = self.runs / "exported.json"
        path.write_text(json.dumps(exported))
        self.page.set_input_files("#import-file", str(path))  # The export reopens as a recorded replay.
        self.page.wait_for_function("MCApp.state.dataset.sourceKind === 'imported file'")
        self.assertEqual(self.page.locator("article.card").count(), 3)

    def test_home_has_seven_buttons_that_open_their_pages(self):
        self.open()
        self.assertTrue(self.page.url.endswith("/") or "#/home" in self.page.url)
        buttons = self.page.locator(".home-grid > a.home-button")
        self.assertEqual(buttons.count(), 7)
        expected = [("world", "Alex · World & Dataset"), ("vision", "Ma · Vision"), ("search", "Fan · Room Search"),
                    ("slam", "Ahmad · SLAM"), ("px4", "Abdal · PX4 Navigation"), ("coordination", "James · Fleet Coordination"),
                    ("combined", "Combined Mission")]
        for index, (demo, title) in enumerate(expected):
            self.assertEqual(buttons.nth(index).get_attribute("data-demo"), demo)
            buttons.nth(index).click()
            self.page.wait_for_timeout(200)
            self.assertTrue(self.page.url.endswith(f"#/demo/{demo}"))
            self.assertEqual(self.page.inner_text("#view h1"), title)
            self.page.click("#view a:has-text('← Home')")
            self.page.wait_for_timeout(150)
            self.assertEqual(self.page.locator(".home-grid > a.home-button").count(), 7)
        # Keyboard: the buttons are reachable with Tab and open with Enter.
        self.page.focus(".home-grid > a.home-button >> nth=0")
        self.page.keyboard.press("Tab")
        self.assertEqual(self.page.evaluate("document.activeElement.dataset.demo"), "vision")
        self.page.keyboard.press("Enter")
        self.page.wait_for_timeout(200)
        self.assertTrue(self.page.url.endswith("#/demo/vision"))

    def test_demo_pages_show_prerequisites_and_refuse_missing_ones(self):
        self.allowed = ("status of 400",)  # The refused start request.
        self.open(route="#/demo/vision")
        self.page.wait_for_selector("text=Prerequisites")
        text = self.view_text()
        self.assertIn("game_figure", text)
        self.assertIn("Checkpoint `best_optimized.pt`", text)
        status = self.page.evaluate("MCHome.status.vision")
        if not status["ready"]:
            self.assertIn("Fix:", text)
            self.page.click("text=Start MA52 with detection")
            self.page.wait_for_selector("text=Not started: Missing prerequisites")
        self.go("#/demo/search")
        self.page.wait_for_selector("text=Pose and map sources")
        self.assertIn("gazebo_ground_truth", self.view_text())
        self.assertIn("Start, pause or resume", self.view_text())
        self.go("#/demo/slam")
        self.assertIn("publish_gt_tf is false", self.view_text())
        self.go("#/demo/px4")
        self.assertTrue(self.page.is_disabled("text=Send waypoint"))
        self.go("#/demo/combined")
        self.assertIn("Combined runner missing", self.view_text())
        self.page.click("text=Open Mission Control dashboard")
        self.page.wait_for_timeout(200)
        self.assertTrue(self.page.url.endswith("#/all"))
        self.assertIn("All simulations", self.view_text())

    def test_world_preview_generate_and_strategy_seeds(self):
        self.open(route="#/demo/world")
        self.page.click("text=Explicit seed")
        self.page.fill("label:has-text('Seed') >> input[type=number]", "4242")
        self.page.click("button:has-text('Preview')")
        self.page.wait_for_selector("text=Preview · seed 4242")
        self.assertEqual(self.page.locator("#view svg rect").count() > 10, True)
        self.page.click("text=No furniture")
        self.page.click("button:has-text('Generate world')")
        self.page.wait_for_function("MCHome.logs.world && MCHome.logs.world.result && MCHome.logs.world.result.seed === 4242", timeout=15000)
        self.page.wait_for_timeout(2200)
        self.assertIn("4242 (explicit)", self.view_text())
        self.assertIn("world-seed4242.sdf", self.view_text())
        self.go("#/demo/strategy")
        text = self.view_text()
        self.assertIn("Optimiser seed (breeding and random candidates)", text)
        self.assertIn("Development scenario seeds", text)
        self.assertIn("Validation scenario seeds", text)

    def test_narrow_drawer_and_keyboard(self):
        self.page.set_viewport_size({"width": 390, "height": 844})
        self.open("?recording=fixture-four-room", "#/s/handoff/map")
        self.assertLessEqual(self.page.evaluate("document.documentElement.scrollWidth"), 390)
        self.page.click("#menu-toggle")
        self.assertEqual(self.page.evaluate("document.activeElement.id"), "back-all")
        for _ in range(3):
            self.page.keyboard.press("Tab")
        self.page.keyboard.press("Tab")
        focused = self.page.evaluate("document.activeElement.textContent.trim()")
        self.assertIn("Fleet", focused)
        self.page.keyboard.press("Enter")
        self.page.wait_for_timeout(250)
        self.assertTrue(self.page.url.endswith("#/s/handoff/fleet"))
        self.assertFalse(self.page.evaluate("document.getElementById('sidebar').classList.contains('open')"))
        self.assertIn("7.5 s", self.page.inner_text("#clock"))  # Selected time kept.
        for route in ("#/s/handoff/overview", "#/s/handoff/cameras", "#/s/handoff/tasks", "#/s/offline/sources", "#/opt",
                      "#/home", "#/demo/world", "#/demo/vision", "#/demo/search", "#/demo/slam", "#/demo/px4",
                      "#/demo/strategy", "#/demo/combined"):
            self.go(route)
            self.assertLessEqual(self.page.evaluate("document.documentElement.scrollWidth"), 392, route)
        self.page.click("#menu-toggle")
        self.page.keyboard.press("Escape")
        self.assertEqual(self.page.evaluate("document.activeElement.id"), "menu-toggle")


@unittest.skipIf(sync_playwright is None, "Playwright is not installed")
class DirectFileMode(unittest.TestCase):
    def test_file_page_explains_replay_only(self):
        with sync_playwright() as pw:
            browser = pw.chromium.launch(args=GL_ARGS)
            page = browser.new_page()
            errors = []
            page.on("pageerror", lambda error: errors.append(str(error)))
            page.goto((ROOT / "mission_dashboard.html").as_uri() + "#/all")
            page.wait_for_selector("[data-banner=direct]")
            self.assertIn("python3 mission_server.py --open", page.inner_text("[data-banner=direct]"))
            self.assertIn("Replay only", page.inner_text("#connection"))
            self.assertTrue(page.locator("text=Start a strategy experiment").is_hidden())
            page.set_input_files("#import-file", str(ROOT / "viewer_fixtures" / "recovery-demo.jsonl"))
            page.wait_for_function("MCApp.state.dataset !== null")
            self.assertEqual(page.locator("article.card").count(), 1)
            browser.close()
            self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
