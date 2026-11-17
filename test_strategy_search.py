"""Small regression checks for the mock strategy races."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest

from strategy_race import DYNAMIC_BASELINE, Scenario, genome, parse_settings, race_trace
from strategy_search import (
    RaceConfig, continuation, load_proposal, load_run, replay, run_experiment, save_run,
)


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


if __name__ == "__main__":
    unittest.main()
