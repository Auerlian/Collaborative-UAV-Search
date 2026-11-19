"""Small regression checks for the mock strategy races."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

from strategy_jobs import StrategyJobs
from strategy_race import DYNAMIC_BASELINE, Scenario, genome, parse_settings, race_trace, rank
from strategy_search import (
    RaceConfig, continuation, load_proposal, load_run, replay, run_experiment, save_run,
    validation_check,
)
import strategy_search


class StrategySearchTests(unittest.TestCase):
    def test_named_settings_and_proposal(self):
        self.assertEqual(parse_settings(asdict(DYNAMIC_BASELINE)), DYNAMIC_BASELINE)
        proposal, rationale = load_proposal(Path(__file__).with_name("strategy_proposal_example.json"))
        self.assertTrue(proposal.nearest_task_first)
        self.assertTrue(rationale)
        for invalid in ({"inspection_backlog": True}, {"nearest_task_first": 1},
                        {"switch_penalty_s": 99}, {"python": "print('hello')"}):
            with self.subTest(settings=invalid), self.assertRaises(ValueError):
                parse_settings(invalid)

    def test_repeat_save_replay_and_continue(self):
        config = RaceConfig(seed=8, generations=0, population=3)
        record = run_experiment(config)
        self.assertEqual(record["status"], "complete")
        self.assertEqual(record, run_experiment(config))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run.json"
            save_run(record, path)
            saved = load_run(path)
            self.assertEqual(continuation(saved, config), parse_settings(record["selected_strategy"]))
            self.assertTrue(replay(saved))
            generation = saved["generation_replays"][0]
            self.assertEqual([lane["label"] for lane in generation["lanes"]],
                             ["fixed", "dynamic", "leader"])
            leader = generation["lanes"][2]
            again = race_trace(parse_settings(leader["strategy"]),
                               Scenario(**generation["scenario"]), config.switch_s)
            self.assertEqual(leader["events"], json.loads(json.dumps(again["events"])))
            self.assertEqual(leader["result"], again["result"])
            self.assertTrue(any("role_applied" in line for line in replay(saved, generation=0)))
            with self.assertRaisesRegex(ValueError, "No saved replay"):
                replay(saved, generation=99)
            with self.assertRaises(ValueError):
                continuation(saved, replace(config, switch_s=2.5))

    def test_duplicate_proposal_keeps_its_explanation(self):
        proposal = replace(DYNAMIC_BASELINE, name="Keep the current settings")
        record = run_experiment(RaceConfig(generations=0, population=3),
                                proposals=[(proposal, "Check the current settings again")])
        saved = record["proposals"][0]
        self.assertEqual(saved["settings"]["name"], proposal.name)
        self.assertEqual(saved["hypothesis"], "Check the current settings again")
        candidate = next(c for c in record["candidates"] if c["id"] == saved["candidate"])
        self.assertEqual(genome(parse_settings(candidate["settings"])), genome(proposal))
        self.assertEqual(len(record["candidates"]), 3)
        self.assertEqual(record["decisions"][0]["candidate"], saved["candidate"])
        self.assertFalse(record["decisions"][0]["accepted"])

    def test_population_counts_baselines_and_proposals(self):
        proposals = [(replace(DYNAMIC_BASELINE, inspection_backlog=n), str(n)) for n in (1, 3, 4)]
        with self.assertRaisesRegex(ValueError, "at least 5 slots"):
            run_experiment(RaceConfig(generations=0, population=3), proposals=proposals)
        record = run_experiment(RaceConfig(generations=1, population=5), proposals=proposals)
        for generation in record["generations"]:
            self.assertLessEqual(len(generation["new_candidates"]), 5)
        genes = [genome(parse_settings(c["settings"])) for c in record["candidates"]]
        self.assertEqual(len(genes), len(set(genes)))

    def test_success_ranking_and_validation(self):
        run = {"scenario": "example/0", "outcome": "completed", "elapsed_s": 20,
               "unresolved_incidents": []}
        incumbent = {"runs": [run], "successes": 1, "mean_elapsed_s": 20, "role_changes": 2}
        for outcome, incidents in (("failed", []), ("timed_out", []), ("completed", ["missing-uav"])):
            fast = {"runs": [{**run, "outcome": outcome, "elapsed_s": 5,
                              "unresolved_incidents": incidents}],
                    "successes": 0, "mean_elapsed_s": None, "role_changes": 0}
            self.assertLess(rank(incumbent), rank(fast))
            self.assertFalse(validation_check(fast, incumbent)[0])

    def test_stopping_a_job_keeps_one_consistent_saved_result(self):
        ready = Event()
        evaluate = strategy_search.evaluate

        def pause_at_diagnostics(settings, scenarios, switch_s, cancel):
            if scenarios[0].name == "unrecovered":
                ready.set()
                if not cancel.wait(5):
                    raise RuntimeError("Test did not stop the job")
            return evaluate(settings, scenarios, switch_s, cancel)

        with tempfile.TemporaryDirectory() as directory:
            jobs = StrategyJobs(Path(directory))
            config = RaceConfig(seed=8, generations=0)
            with patch("strategy_search.evaluate", side_effect=pause_at_diagnostics):
                run_id = jobs.start(config)
                try:
                    self.assertTrue(ready.wait(5))
                    with self.assertRaises(RuntimeError):
                        jobs.start(config)
                finally:
                    jobs.stop()
                    jobs.worker_thread.join(5)
            self.assertFalse(jobs.worker_thread.is_alive())
            record = load_run(Path(directory) / f"{run_id}.json")
            self.assertEqual(record["status"], "stopped")
            self.assertEqual(record["selected_from"], "incumbent")
            self.assertEqual(record["selected_strategy"], asdict(DYNAMIC_BASELINE))
            self.assertTrue(record["candidates"])
            self.assertTrue(record["generation_replays"])
            self.assertIn("because the experiment stopped", record["decision_summary"])
            self.assertTrue(any(d.get("validation_passed") for d in record["decisions"]))
            self.assertFalse(any(d["accepted"] for d in record["decisions"]))
            with self.assertRaises(ValueError):
                continuation(record, config)

    def test_completed_job_can_be_continued(self):
        with tempfile.TemporaryDirectory() as directory:
            jobs = StrategyJobs(Path(directory))
            config = RaceConfig(seed=8, generations=0, population=3)
            first = jobs.start(config)
            jobs.worker_thread.join(5)
            original = (Path(directory) / f"{first}.json").read_bytes()
            second = jobs.start(config, previous=first)
            jobs.worker_thread.join(5)
            self.assertEqual(jobs.read(second)["status"], "complete")
            self.assertEqual(jobs.read(second)["parent_run"], jobs.read(first)["run_id"])
            self.assertEqual((Path(directory) / f"{first}.json").read_bytes(), original)


if __name__ == "__main__":
    unittest.main()
