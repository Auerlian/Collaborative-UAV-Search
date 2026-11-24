"""Evolve fleet plans (roles, risk profiles, task policy) on test maps, with a validation gate.

1. Build development and validation test maps from generated-world seeds (fleet_testmaps.py).
2. Start from random plans plus the hand-made baselines; each generation, race every plan on the same
   development maps (fleet_sim.py), keep the best (elitism), and breed the rest by tournament selection,
   crossover of whole drones (a role stays with its risk profile) and mutation scaled to each gene's range.
3. Race the best plans of the run on the separate validation maps. The best validation score wins, and is
   compared with the baselines on those same maps, so the page can say honestly whether evolution helped.

Lower scores are better: the time to find every target, plus fixed penalties for missed targets, lost drones and
crashes nobody investigated (see fleet_sim.py). Everything is seeded and deterministic for a given config.

    python3 fleet_evolution.py --generations 20 --population 24 --out mission_runs/evolution/run.json
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import json
import os
from pathlib import Path
import random
import time

import fleet_sim as fs
import fleet_testmaps as ft

FORMAT = "fleet-evolution-v3"   # v3: transit speed per profile (v2: mission-control policy, profile library)
OBJECTIVE = ("find every target as fast as possible; +300 s per missed target, +300 s per lost drone, "
             "+150 s per crash nobody investigated (lower is better)")

BALANCED = fs.RiskProfile(0.7, 0.35, 1.2, 1, 0.15, 0.9)
CAUTIOUS = fs.RiskProfile(0.4, 0.55, 2.5, 0, 0.25, 0.5)
BOLD = fs.RiskProfile(1.1, 0.2, 0.5, 3, 0.05, 1.4)


def baselines(drones: int) -> dict:
    """Hand-made plans to beat: the same team in three common set-ups, with fixed roles and profiles
    (mission control only hands explorers over to searching and lets idle investigators search)."""
    def team(*assignments):
        return fs.fixed_plan([assignments[i % len(assignments)] for i in range(drones)])
    return {
        "all balanced finders": team(("finder", BALANCED)),
        "explorer + finders": team(("explorer", BALANCED), ("finder", BALANCED)),
        "cautious, bold + investigator": team(("finder", CAUTIOUS), ("finder", BOLD), ("investigator", BALANCED)),
    }


@dataclass(frozen=True)
class EvolutionConfig:
    seed: int = 1
    drones: int = 3
    generations: int = 30
    population: int = 32
    elite: int = 2
    tournament: int = 3
    mutation: float = 0.3
    dev_maps: int = 24
    val_maps: int = 24
    finalists: int = 5
    hazards: str = "some"
    difficulty: str = "medium"

    def check(self) -> "EvolutionConfig":
        limits = {"drones": (1, 5), "generations": (1, 200), "population": (4, 200), "elite": (0, 20),
                  "tournament": (2, 10), "dev_maps": (1, 100), "val_maps": (1, 100), "finalists": (1, 20)}
        for name, (lo, hi) in limits.items():
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or not lo <= value <= hi:
                raise ValueError(f"{name} must be a whole number from {lo} to {hi}")
        if not isinstance(self.seed, int) or isinstance(self.seed, bool) or not 0 <= self.seed < 2 ** 31:
            raise ValueError("seed must be a whole number from 0")
        if not isinstance(self.mutation, (int, float)) or not 0.0 <= self.mutation <= 1.0:
            raise ValueError("mutation must be from 0 to 1")
        if self.elite >= self.population:
            raise ValueError("elite must be smaller than the population")
        if self.hazards not in ft.HAZARD_LEVELS:
            raise ValueError(f"hazards must be one of {', '.join(ft.HAZARD_LEVELS)}")
        if self.difficulty not in ("easy", "medium", "hard"):
            raise ValueError("difficulty must be easy, medium or hard")
        return self

    def dev_seeds(self) -> list:
        return [self.seed * 1000 + i for i in range(self.dev_maps)]

    def val_seeds(self) -> list:
        return [self.seed * 1000 + 500 + i for i in range(self.val_maps)]


# ---------- genome operators ----------
def clip(value, lo, hi):
    return max(lo, min(hi, value))


def random_risk(rng: random.Random) -> fs.RiskProfile:
    r = fs.RISK_RANGES
    return fs.RiskProfile(round(rng.uniform(*r["speed_mps"]), 3), round(rng.uniform(*r["clearance_m"]), 3),
                          round(rng.uniform(*r["dwell_s"]), 3), rng.randint(*r["hazard_tolerance"]),
                          round(rng.uniform(*r["battery_reserve"]), 3), round(rng.uniform(*r["transit_mps"]), 3))


def random_rules(rng: random.Random) -> fs.ControlRules:
    r = fs.RULE_RANGES
    return fs.ControlRules(rng.random() < 0.7, rng.choice(fs.CRASH_RESPONSES), rng.random() < 0.7,
                           round(rng.uniform(*r["escalate_after"]), 3), rng.randint(*r["max_escalations"]),
                           round(rng.uniform(*r["low_battery"]), 3) if rng.random() < 0.5 else 0.0,
                           rng.random() < 0.3)


def random_plan(rng: random.Random, drones: int) -> fs.FleetPlan:
    roles = rng.choices(fs.ROLES, weights=(1, 2, 1), k=drones)
    p = fs.POLICY_RANGES
    policy = fs.FleetPolicy(round(rng.uniform(*p["distance_weight"]), 3), round(rng.uniform(*p["small_room_first"]), 3),
                            rng.random() < 0.7)
    profiles = tuple(random_risk(rng) for _ in range(fs.MAX_PROFILES))
    return fs.FleetPlan(tuple(fs.DronePlan(role, rng.randrange(fs.MAX_PROFILES)) for role in roles),
                        profiles, policy, random_rules(rng))


def mutate_value(rng, value, lo, hi, rate):
    if rng.random() >= rate:
        return value
    return round(clip(value + rng.gauss(0.0, 0.15 * (hi - lo)), lo, hi), 3)


def mutate_risk(risk: fs.RiskProfile, rng: random.Random, rate: float) -> fs.RiskProfile:
    r = fs.RISK_RANGES
    tolerance = risk.hazard_tolerance
    if rng.random() < rate / 2:
        tolerance = clip(tolerance + rng.choice((-1, 1)), *r["hazard_tolerance"])
    return fs.RiskProfile(mutate_value(rng, risk.speed_mps, *r["speed_mps"], rate),
                          mutate_value(rng, risk.clearance_m, *r["clearance_m"], rate),
                          mutate_value(rng, risk.dwell_s, *r["dwell_s"], rate), tolerance,
                          mutate_value(rng, risk.battery_reserve, *r["battery_reserve"], rate),
                          mutate_value(rng, risk.travel_mps, *r["transit_mps"], rate))


def flip(rng, value, rate):
    return (not value) if rng.random() < rate / 4 else value


def mutate(plan: fs.FleetPlan, rng: random.Random, rate: float) -> fs.FleetPlan:
    profiles = tuple(mutate_risk(p, rng, rate) for p in plan.profiles)
    drones = tuple(fs.DronePlan(rng.choice(fs.ROLES) if rng.random() < rate / 3 else d.role,
                                rng.randrange(len(profiles)) if rng.random() < rate / 3 else d.profile)
                   for d in plan.drones)
    p, pol = fs.POLICY_RANGES, plan.policy
    policy = fs.FleetPolicy(mutate_value(rng, pol.distance_weight, *p["distance_weight"], rate),
                            mutate_value(rng, pol.small_room_first, *p["small_room_first"], rate),
                            flip(rng, pol.research, rate))
    r, ru = fs.RULE_RANGES, plan.rules
    escalations = ru.max_escalations
    if rng.random() < rate / 3:
        escalations = clip(escalations + rng.choice((-1, 1)), *r["max_escalations"])
    low = ru.low_battery
    if rng.random() < rate / 4:
        low = 0.0 if low else round(rng.uniform(*r["low_battery"]), 3)
    rules = fs.ControlRules(flip(rng, ru.explorer_handover, rate),
                            rng.choice(fs.CRASH_RESPONSES) if rng.random() < rate / 4 else ru.crash_response,
                            flip(rng, ru.idle_investigators_search, rate),
                            mutate_value(rng, ru.escalate_after, *r["escalate_after"], rate), escalations,
                            mutate_value(rng, low, *r["low_battery"], rate) if low else 0.0,
                            flip(rng, ru.crash_caution, rate))
    return fs.FleetPlan(drones, profiles, policy, rules)


def crossover(a: fs.FleetPlan, b: fs.FleetPlan, rng: random.Random) -> fs.FleetPlan:
    """Each drone's starting role and profile come from one parent; each profile in the library, the task
    policy and each control rule come from one parent too."""
    if len(a.profiles) != len(b.profiles):
        return a if rng.random() < 0.5 else b      # baselines with a smaller library breed by mutation only
    drones = tuple(x if rng.random() < 0.5 else y for x, y in zip(a.drones, b.drones))
    profiles = tuple(x if rng.random() < 0.5 else y for x, y in zip(a.profiles, b.profiles))
    ra, rb = asdict(a.rules), asdict(b.rules)
    rules = fs.ControlRules(**{k: ra[k] if rng.random() < 0.5 else rb[k] for k in ra})
    return fs.FleetPlan(drones, profiles, a.policy if rng.random() < 0.5 else b.policy, rules)


def key(plan: fs.FleetPlan) -> str:
    return json.dumps(plan.to_dict(), sort_keys=True)


# ---------- evaluation (optionally in worker processes) ----------
_MAPS = {}


def _init_worker(dev, val, hazards, difficulty):
    _MAPS["dev"] = ft.build_set(dev, hazards, difficulty)
    _MAPS["val"] = ft.build_set(val, hazards, difficulty)


def _evaluate(args):
    plan_dict, which = args
    return fs.evaluate(fs.FleetPlan.from_dict(plan_dict), _MAPS[which])


class Evaluator:
    """Scores plans on the development or validation maps, caching results by plan."""

    def __init__(self, config: EvolutionConfig, workers: int | None = None):
        self.config = config
        self.cache = {}
        workers = workers if workers is not None else min(4, os.cpu_count() or 1)
        init = (config.dev_seeds(), config.val_seeds(), config.hazards, config.difficulty)
        if workers > 1:
            self.pool = ProcessPoolExecutor(workers, initializer=_init_worker, initargs=init)
        else:
            self.pool = None
            _init_worker(*init)

    def score(self, plans, which="dev") -> list:
        todo = [p for p in {key(p): p for p in plans}.values() if (key(p), which) not in self.cache]
        jobs = [(p.to_dict(), which) for p in todo]
        results = list(self.pool.map(_evaluate, jobs, chunksize=2)) if self.pool else [_evaluate(j) for j in jobs]
        for p, r in zip(todo, results):
            self.cache[(key(p), which)] = r
        return [self.cache[(key(p), which)] for p in plans]

    def close(self):
        if self.pool:
            self.pool.shutdown(cancel_futures=True)


def describe(plan: fs.FleetPlan) -> str:
    parts = []
    for i, d in enumerate(plan.drones):
        r = plan.profiles[d.profile]
        parts.append(f"drone {i + 1}: {d.role}, profile {d.profile} (search {r.speed_mps:.2f} m/s, "
                     f"transit {r.travel_mps:.2f} m/s, clr {r.clearance_m:.2f} m, "
                     f"dwell {r.dwell_s:.1f} s, hazard <= {r.hazard_tolerance}, reserve {r.battery_reserve:.0%})")
    ru = plan.rules
    parts.append(f"rules: handover {ru.explorer_handover}, crash {ru.crash_response}, idle investigators search "
                 f"{ru.idle_investigators_search}, escalate after {ru.escalate_after:.0%} x{ru.max_escalations}, "
                 f"low battery {ru.low_battery:.0%}, crash caution {ru.crash_caution}")
    return "; ".join(parts)


def evolve(config: EvolutionConfig, progress=None, stop=None, workers: int | None = None) -> dict:
    """Run the evolution and return the JSON-ready record. progress(record) is called after each generation."""
    config.check()
    started = time.time()
    rng = random.Random(f"fleet-evolution:{config.seed}")
    base = baselines(config.drones)
    record = {"format": FORMAT, "objective": OBJECTIVE, "config": asdict(config),
              "model": {"deadline_s": fs.DEADLINE_S, "risk_ranges": fs.RISK_RANGES, "policy_ranges": fs.POLICY_RANGES,
                        "rule_ranges": fs.RULE_RANGES, "roles": list(fs.ROLES), "crash_responses": list(fs.CRASH_RESPONSES)},
              "dev_seeds": config.dev_seeds(), "val_seeds": config.val_seeds(),
              "generations": [], "state": "running", "baselines": {}, "best": None, "finalists": []}
    evaluator = Evaluator(config, workers)
    try:
        base_dev = dict(zip(base, evaluator.score(list(base.values()), "dev")))
        record["baselines"] = {name: {"plan": plan.to_dict(), "dev": base_dev[name]} for name, plan in base.items()}
        population = list(base.values()) + [random_plan(rng, config.drones)
                                            for _ in range(config.population - len(base))]
        champions = []   # best plan of each generation
        for generation in range(config.generations):
            if stop is not None and stop.is_set():
                record["state"] = "stopped"
                break
            scores = evaluator.score(population, "dev")
            ranked = sorted(zip(population, scores), key=lambda ps: (ps[1]["score"], key(ps[0])))
            best_plan, best = ranked[0]
            champions.append(best_plan)
            values = [s["score"] for s in scores]
            record["generations"].append({
                "generation": generation, "best": best["score"], "mean": round(sum(values) / len(values), 2),
                "worst": max(values), "success_rate": best["success_rate"], "found_rate": best["found_rate"],
                "lost_per_mission": best["lost_per_mission"], "plan": best_plan.to_dict(),
                "role_changes": best["role_changes"], "profile_changes": best["profile_changes"],
                "roles": sorted(d.role for d in best_plan.drones), "elapsed_s": round(time.time() - started, 1)})
            if progress:
                progress(record)
            if generation == config.generations - 1:
                break
            elite = [p for p, _ in ranked[:config.elite]]

            def pick():
                group = rng.sample(ranked, config.tournament)
                return min(group, key=lambda ps: ps[1]["score"])[0]

            children = []
            while len(elite) + len(children) < config.population:
                child = mutate(crossover(pick(), pick(), rng), rng, config.mutation)
                children.append(child)
            population = elite + children
        # Validation gate: the best few plans of the run and the baselines on maps never used for selection.
        pool = {}
        for plan in reversed(champions):
            pool.setdefault(key(plan), plan)
        last = sorted(zip(population, evaluator.score(population, "dev")), key=lambda ps: ps[1]["score"])
        for plan, _ in last:
            if len(pool) >= config.finalists:
                break
            pool.setdefault(key(plan), plan)
        finalists = list(pool.values())[:config.finalists]
        val = evaluator.score(finalists, "val")
        dev = evaluator.score(finalists, "dev")
        base_val = dict(zip(base, evaluator.score(list(base.values()), "val")))
        for name in base:
            record["baselines"][name]["val"] = base_val[name]
        rows = sorted(zip(finalists, dev, val), key=lambda row: row[2]["score"])
        record["finalists"] = [{"plan": p.to_dict(), "dev": d, "val": v, "summary": describe(p)} for p, d, v in rows]
        winner, wdev, wval = rows[0]
        best_base = min(base_val, key=lambda n: base_val[n]["score"])
        record["best"] = {"plan": winner.to_dict(), "dev": wdev, "val": wval, "summary": describe(winner),
                          "beats_baselines": all(wval["score"] < base_val[n]["score"] for n in base),
                          "best_baseline": best_base,
                          "improvement_s": round(base_val[best_base]["score"] - wval["score"], 1)}
        if record["state"] == "running":
            record["state"] = "finished"
    except Exception as error:   # noqa: BLE001 - the record says what went wrong
        record["state"] = "failed"
        record["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        record["elapsed_s"] = round(time.time() - started, 1)
        evaluator.close()
        if progress:
            progress(record)
    return record


def replay(plan: fs.FleetPlan, seed: int, hazards: str, difficulty: str) -> dict:
    """One traced mission of a plan on one test map, for the page's replay."""
    test_map = ft.build(seed, hazards, ft.gw.Settings(detail="basic", target_difficulty=difficulty))
    result = fs.simulate(plan, test_map, trace=True)
    return {"map": test_map.summary(), "result": result, "plan": plan.to_dict()}


def main(argv=None) -> int:
    defaults = EvolutionConfig()
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    for name, value in asdict(defaults).items():
        parser.add_argument(f"--{name.replace('_', '-')}", type=type(value), default=value)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--workers", type=int, default=None)
    args = parser.parse_args(argv)
    config = EvolutionConfig(**{k: getattr(args, k) for k in asdict(defaults)})

    def show(record):
        if record["generations"] and record["state"] == "running":
            g = record["generations"][-1]
            print(f"generation {g['generation']:3d}  best {g['best']:8.1f}  mean {g['mean']:8.1f}  "
                  f"success {g['success_rate']:.0%}  roles {', '.join(g['roles'])}  {g['elapsed_s']} s", flush=True)

    record = evolve(config, show, workers=args.workers)
    best = record["best"]
    print(f"winner on validation maps: {best['val']['score']} (success {best['val']['success_rate']:.0%}); "
          f"best baseline '{best['best_baseline']}': {record['baselines'][best['best_baseline']]['val']['score']}")
    print(best["summary"])
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(record, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
