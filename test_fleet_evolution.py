"""Test maps, the fleet mission simulation and the evolutionary search."""
import unittest

import fleet_evolution as fe
import fleet_sim as fs
import fleet_testmaps as ft
import generate_world as gw

BALANCED = fs.RiskProfile(0.7, 0.35, 1.2, 1, 0.15)


def team(*assignments, rules=fs.ControlRules()):
    return fs.fixed_plan(assignments, rules=rules)


class TestMapTests(unittest.TestCase):
    def test_a_test_map_is_the_generated_world_of_its_seed_plus_hazards(self):
        settings = gw.Settings(detail="basic", target_difficulty="medium")
        rooms, types, _w, doors, _f, targets, spawns, _d, _n = gw.generate(7, settings, False)
        m = ft.build(7, "some", settings)
        self.assertEqual([r.type for r in m.rooms], types)
        self.assertEqual(len(m.doors), len(doors))
        self.assertEqual(len(m.targets), len(targets))
        self.assertEqual(m.start_room, spawns[0].room)
        self.assertEqual(m.rooms[m.start_room].hazard, 0)          # never a hazard where the drones start
        self.assertTrue(ft.connected(len(m.rooms), m.doors))       # blocked doors never cut a room off
        again = ft.build(7, "some", settings)
        self.assertEqual([r.hazard for r in again.rooms], [r.hazard for r in m.rooms])
        self.assertEqual([d.blocked for d in again.doors], [d.blocked for d in m.doors])

    def test_no_hazards_means_none(self):
        m = ft.build(3, "none")
        self.assertFalse(any(r.hazard for r in m.rooms) or any(d.blocked for d in m.doors))

    def test_routes_follow_open_doors(self):
        m = ft.build(3, "none")
        metres, doors = m.route(m.start_room, m.start_room)
        self.assertEqual((metres, doors), (0.0, []))
        for room in m.rooms:
            metres, doors = m.route(m.start_room, room.id)
            self.assertLess(metres, float("inf"))
            self.assertTrue(all(not m.doors[i].blocked for i in doors))


class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.maps = ft.build_set(range(40, 46), "some", "medium")

    def test_same_plan_same_map_same_result(self):
        plan = team(("explorer", BALANCED), ("finder", BALANCED),
                    ("investigator", BALANCED))
        for m in self.maps:
            self.assertEqual(fs.simulate(plan, m), fs.simulate(plan, m))

    def test_drones_only_search_rooms_they_know_about_and_may_enter(self):
        cautious = fs.RiskProfile(0.5, 0.4, 1.5, 0, 0.2)
        plan = team(("finder", cautious), ("explorer", BALANCED), ("finder", BALANCED))
        for m in self.maps:
            trace = fs.simulate(plan, m, trace=True)["trace"]
            known_at = {m.start_room: 0.0}
            for e in trace["events"]:
                if e["kind"] == "revealed":
                    known_at.setdefault(e["room"], e["t"])
            for e in trace["events"]:
                if e["kind"] == "task" and e["task"] == "search":
                    # Causality: a room is searched only after someone revealed it.
                    self.assertLessEqual(known_at[e["room"]], e["t"])
                    tolerance = plan.profiles[plan.drones[e["drone"]].profile].hazard_tolerance
                    self.assertLessEqual(m.rooms[e["room"]].hazard, tolerance)

    def test_crashed_drones_close_rooms_until_an_investigator_comes(self):
        bold = fs.RiskProfile(1.2, 0.15, 0.3, 3, 0.0)
        plan = team(("finder", bold), ("finder", bold), ("investigator", BALANCED))
        crashes = resolved = 0
        for m in ft.build_set(range(60, 72), "many", "medium"):
            result = fs.simulate(plan, m, trace=True)
            kinds = [e["kind"] for e in result["trace"]["events"]]
            crashes += kinds.count("crash")
            resolved += kinds.count("resolved")
            self.assertEqual(result["lost"], kinds.count("crash"))
            self.assertEqual(result["unresolved"], kinds.count("crash") - kinds.count("resolved"))
        self.assertGreater(crashes, 0)
        self.assertGreater(resolved, 0)

    def test_risk_trades_off_both_ways(self):
        maps = ft.build_set(range(100, 116), "some", "medium")
        cautious = fs.evaluate(team(*[("finder", fs.RiskProfile(0.4, 0.55, 2.5, 0, 0.25))] * 3), maps)
        bold = fs.evaluate(team(*[("finder", fs.RiskProfile(1.1, 0.2, 0.5, 3, 0.05))] * 3), maps)
        self.assertLess(cautious["lost_per_mission"], bold["lost_per_mission"])    # caution saves drones
        self.assertGreater(bold["coverage"], cautious["coverage"])                 # boldness reaches more rooms

    def test_detection_rises_with_dwell_and_falls_with_speed_and_clearance(self):
        slow = fs.RiskProfile(0.5, 0.3, 2.0, 0, 0.1)
        self.assertGreater(fs.detection("near", slow), fs.detection("near", fs.RiskProfile(0.5, 0.3, 0.3, 0, 0.1)))
        self.assertGreater(fs.detection("open", slow), fs.detection("open", fs.RiskProfile(1.2, 0.3, 2.0, 0, 0.1)))
        self.assertGreater(fs.detection("hidden", slow), fs.detection("hidden", fs.RiskProfile(0.5, 0.6, 2.0, 0, 0.1)))

    def test_plans_round_trip_and_unknown_roles_are_refused(self):
        plan = team(("finder", BALANCED))
        self.assertEqual(fs.FleetPlan.from_dict(plan.to_dict()), plan)
        bad = plan.to_dict()
        bad["drones"][0]["role"] = "pilot"
        with self.assertRaises(ValueError):
            fs.FleetPlan.from_dict(bad)
        bad = plan.to_dict()
        bad["drones"][0]["profile"] = 5
        with self.assertRaises(ValueError):
            fs.FleetPlan.from_dict(bad)


class MissionControlTests(unittest.TestCase):
    """The control rules change roles and profiles during a mission, and say why."""

    def decisions(self, plan, maps):
        out = []
        for m in maps:
            out += [e for e in fs.simulate(plan, m, trace=True)["trace"]["events"] if e["kind"] == "control"]
        return out

    def test_the_nearest_drone_investigates_a_crash_and_then_returns_to_its_role(self):
        bold = fs.RiskProfile(1.2, 0.15, 0.3, 3, 0.0)
        rules = fs.ControlRules(crash_response="nearest")
        plan = team(("finder", bold), ("finder", BALANCED), ("finder", BALANCED), rules=rules)
        maps = ft.build_set(range(60, 72), "many", "medium")
        events = self.decisions(plan, maps)
        sent = [e for e in events if e["change"] == "role" and e["to"] == "investigator"]
        back = [e for e in events if e["change"] == "role" and e["from"] == "investigator" and e["to"] == "finder"]
        self.assertTrue(sent and back)
        self.assertTrue(all("crash" in e["why"] for e in sent + back))
        # Without the rule, finders never take on investigations.
        fixed = team(("finder", bold), ("finder", BALANCED), ("finder", BALANCED))
        self.assertFalse([e for e in self.decisions(fixed, maps) if e["change"] == "role"])

    def test_explorers_hand_over_or_stay_explorers(self):
        maps = ft.build_set(range(40, 46), "none", "medium")
        handover = team(("explorer", BALANCED), ("finder", BALANCED))
        events = self.decisions(handover, maps)
        self.assertTrue(any(e["from"] == "explorer" and e["to"] == "finder" for e in events if e["change"] == "role"))
        keep = team(("explorer", BALANCED), ("finder", BALANCED), rules=fs.ControlRules(explorer_handover=False))
        self.assertFalse([e for e in self.decisions(keep, maps) if e["change"] == "role"])

    def test_escalation_moves_a_drone_to_a_bolder_profile_late_in_the_mission(self):
        cautious = fs.RiskProfile(0.6, 0.35, 1.2, 0, 0.15)
        bold = fs.RiskProfile(0.8, 0.3, 1.0, 3, 0.1)
        plan = fs.FleetPlan((fs.DronePlan("finder", 0), fs.DronePlan("finder", 0)), (cautious, bold),
                            rules=fs.ControlRules(escalate_after=0.2, max_escalations=1))
        events = [e for e in self.decisions(plan, ft.build_set(range(60, 72), "many", "medium")) if e["change"] == "profile"]
        self.assertTrue(events)
        self.assertTrue(all(e["t"] >= 0.2 * fs.DEADLINE_S and e["to"] == 1 for e in events))

    def test_low_battery_switches_to_the_most_cautious_profile(self):
        careful = fs.RiskProfile(0.5, 0.5, 1.5, 0, 0.2)
        fast = fs.RiskProfile(1.2, 0.2, 0.5, 1, 0.05)
        plan = fs.FleetPlan((fs.DronePlan("finder", 1),) * 3, (careful, fast), rules=fs.ControlRules(low_battery=0.5))
        events = [e for e in self.decisions(plan, ft.build_set(range(40, 46), "none", "medium")) if e["change"] == "profile"]
        self.assertTrue(events and all(e["to"] == 0 and "battery" in e["why"] for e in events))

    def test_crash_caution_stops_entries_at_the_crash_level(self):
        bold = fs.RiskProfile(1.2, 0.15, 0.3, 3, 0.0)
        plan = team(("finder", bold), ("finder", bold), ("finder", bold), rules=fs.ControlRules(crash_caution=True))
        checked = 0
        for m in ft.build_set(range(60, 72), "many", "medium"):
            events = fs.simulate(plan, m, trace=True)["trace"]["events"]
            caution = next((e for e in events if e["kind"] == "control" and e["change"] == "caution"), None)
            if caution is None:
                continue
            checked += 1
            later = [e for e in events if e["kind"] == "task" and e["task"] == "search" and e["t"] > caution["t"]]
            self.assertTrue(all(m.rooms[e["room"]].hazard <= caution["to"] for e in later))
        self.assertGreater(checked, 0)


class EvolutionTests(unittest.TestCase):
    def test_a_small_run_is_deterministic_and_validated(self):
        config = fe.EvolutionConfig(seed=3, generations=3, population=8, dev_maps=3, val_maps=3, finalists=3)
        first = fe.evolve(config, workers=1)
        second = fe.evolve(config, workers=1)
        self.assertEqual(first["state"], "finished")
        self.assertEqual(first["best"], second["best"])
        self.assertEqual(len(first["generations"]), 3)
        bests = [g["best"] for g in first["generations"]]
        self.assertEqual(bests, sorted(bests, reverse=True))        # elitism: the best never gets worse
        vals = [f["val"]["score"] for f in first["finalists"]]
        self.assertEqual(vals, sorted(vals))                        # the winner is chosen on validation maps
        self.assertEqual(first["best"]["val"], first["finalists"][0]["val"])
        self.assertEqual(set(first["baselines"]), set(fe.baselines(3)))
        self.assertTrue(all("val" in b for b in first["baselines"].values()))

    def test_mutation_keeps_genes_in_range(self):
        import random
        rng = random.Random(1)
        plan = fe.random_plan(rng, 4)
        for _ in range(200):
            plan = fe.mutate(plan, rng, 1.0)
        for profile in plan.profiles:
            for name, (lo, hi) in fs.RISK_RANGES.items():
                self.assertTrue(lo <= getattr(profile, name) <= hi, name)
        for d in plan.drones:
            self.assertIn(d.role, fs.ROLES)
            self.assertTrue(0 <= d.profile < len(plan.profiles))
        for name, (lo, hi) in fs.RULE_RANGES.items():
            self.assertTrue(lo <= getattr(plan.rules, name) <= hi, name)
        self.assertIn(plan.rules.crash_response, fs.CRASH_RESPONSES)

    def test_bad_configs_are_refused(self):
        for bad in ({"population": 2}, {"elite": 40}, {"hazards": "lots"}, {"difficulty": "brutal"},
                    {"mutation": 2.0}, {"generations": True}):
            with self.assertRaises(ValueError):
                fe.EvolutionConfig(**bad).check()



class JobTests(unittest.TestCase):
    def test_a_run_is_followed_saved_listed_and_replayed(self):
        import tempfile
        import time
        from pathlib import Path

        import fleet_jobs
        with tempfile.TemporaryDirectory() as folder:
            jobs = fleet_jobs.FleetJobs(Path(folder), workers=1)
            config = fleet_jobs.parse_config({"generations": 2, "population": 6, "dev_maps": 2, "val_maps": 2,
                                              "finalists": 2, "seed": 4})
            run_id = jobs.start(config)
            with self.assertRaises(RuntimeError):
                jobs.start(config)                                  # one run at a time
            deadline = time.time() + 120
            while jobs.read(run_id)["state"] == "running" and time.time() < deadline:
                time.sleep(0.1)
            record = jobs.read(run_id)
            self.assertEqual(record["state"], "finished")
            self.assertTrue((Path(folder) / f"{run_id}.json").is_file())
            self.assertEqual(jobs.list()[0]["id"], run_id)
            replay = jobs.replay(run_id, "best", record["val_seeds"][0])
            self.assertEqual(replay["map"]["seed"], record["val_seeds"][0])
            self.assertIn("trace", replay["result"])
            for bad in (("best", -1), ("nobody", 1), ("generation:99", 1)):
                with self.assertRaises(ValueError):
                    jobs.replay(run_id, *bad)
            with self.assertRaises(ValueError):
                jobs.read("../etc/passwd")
            with self.assertRaises(ValueError):
                fleet_jobs.parse_config({"generations": 2, "colour": "red"})



class TransitSpeedTests(unittest.TestCase):
    """Transit speed (between rooms) is evolved apart from search speed (between viewpoints)."""

    def test_old_profiles_travel_at_their_search_speed(self):
        self.assertEqual(fs.RiskProfile(0.5, 0.3, 1.0, 1, 0.1).travel_mps, 0.5)
        self.assertEqual(fs.RiskProfile(0.5, 0.3, 1.0, 1, 0.1, 1.2).travel_mps, 1.2)
        plan = fs.FleetPlan.from_dict({"drones": [{"role": "finder", "profile": 0}],
                                       "profiles": [{"speed_mps": 0.5, "clearance_m": 0.3, "dwell_s": 1.0,
                                                     "hazard_tolerance": 1, "battery_reserve": 0.1}]})
        self.assertEqual(plan.profiles[0].travel_mps, 0.5)

    def test_faster_transit_reaches_targets_sooner_and_doors_stay_slow(self):
        slow = fs.RiskProfile(0.5, 0.3, 1.0, 1, 0.1, 0.5)
        fast = fs.RiskProfile(0.5, 0.3, 1.0, 1, 0.1, 1.4)
        self.assertEqual(fs.door_crash(fast), fs.door_crash(slow))    # as deployed: doors at 0.3 m/s
        self.assertGreater(fs.hazard_rate(2, fast, fast.travel_mps), fs.hazard_rate(2, slow, slow.travel_mps))
        self.assertEqual(fs.detection("near", fast), fs.detection("near", slow))   # search is unchanged
        maps = ft.build_set(range(6), "none")
        quick = fs.evaluate(fs.fixed_plan([("finder", fast)] * 3), maps)
        steady = fs.evaluate(fs.fixed_plan([("finder", slow)] * 3), maps)
        self.assertLess(quick["mean_time_all_found"], steady["mean_time_all_found"])

    def test_evolution_explores_transit_speed(self):
        import random
        rng = random.Random(3)
        speeds = {fe.random_risk(rng).transit_mps for _ in range(20)}
        lo, hi = fs.RISK_RANGES["transit_mps"]
        self.assertTrue(all(lo <= v <= hi for v in speeds) and len(speeds) > 10)


if __name__ == "__main__":
    unittest.main()
