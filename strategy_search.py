"""Seeded search over the supported strategy settings, with a validation gate.

1. Race the fixed-role baseline, the dynamic baseline and the current strategy
   (the incumbent) on the development scenarios.
2. Breed a small, bounded number of candidates with a seeded random generator
   and race each one on the same development scenarios.
3. Race the best few candidates, and any supplied proposals, on separate
   validation scenarios. A candidate replaces the incumbent only if it keeps
   every incumbent validation success and its validation score is not worse.
4. Save the settings, seeds, results, parents and reasons as JSON.

Every race is a mock (see strategy_race.py). No LLM, network or ROS is needed.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path
from random import Random
from threading import Event

from strategy_race import (
    DEADLINE_S, DYNAMIC_BASELINE, FIXED_BASELINE, GENES, MODEL_VERSION, OBJECTIVE, SCENARIOS, STEP_S,
    WORK_S, StrategySettings, evaluate, fixture, genome, is_success, parse_settings, race, rank,
)

FORMAT = "strategy-race-v1"
DIAGNOSTICS = ("unrecovered",)  # Reported beside the result; never part of fitness.
MAX_PROPOSALS = 3
VALIDATION_NOTE = ("The validation scenarios are reused by every run and decide which candidate "
                   "is kept, so they are part of selection. They are not an untouched final test.")
LIMITS = [
    "All races are mock missions on one four-room graph; scenarios change timing, a blocked "
    "doorway or a lost UAV, not the geometry.",
    "Timing is deterministic: the same settings, scenarios and seeds always give the same result.",
    "The search space is small (5 settings, 96 combinations, 50 that behave differently).",
    "The mock operator, mapping and executor answer at fixture times; nothing comes from a real UAV.",
]


@dataclass(frozen=True)
class RaceConfig:
    """Everything that decides a run's result. Times are simulation seconds."""
    seed: int = 7
    generations: int = 2
    population: int = 6
    finalists: int = 3
    switch_s: float = 2.0  # Mock executor time to change routine. Physical cost, not a gene.
    development: tuple = ("nominal", "blocked", "offline")
    development_seeds: tuple = (0, 101)
    validation: tuple = ("store-blocked", "explorer-lost")
    validation_seeds: tuple = (202, 303)


def parse_config(data: dict) -> RaceConfig:
    """Build a RaceConfig from a dict and check every field and bound."""
    if not isinstance(data, dict):
        raise ValueError("Race settings must be a JSON object")
    unknown = set(data) - set(RaceConfig.__dataclass_fields__)
    if unknown:
        raise ValueError("Unknown race settings: " + ", ".join(sorted(unknown)))
    values = dict(data)
    for name in ("development", "development_seeds", "validation", "validation_seeds"):
        if name in values:
            if not isinstance(values[name], (list, tuple)):
                raise ValueError(f"{name} must be a list")
            values[name] = tuple(values[name])
    config = RaceConfig(**values)
    for name, low, high in (("seed", 0, 2**31 - 1), ("generations", 0, 10),
                            ("population", 3, 12), ("finalists", 1, 5)):
        _check_int(getattr(config, name), name, low, high)
    switch = config.switch_s
    if (isinstance(switch, bool) or not isinstance(switch, (int, float))
            or not 0 <= switch <= 3 or switch / STEP_S != int(switch / STEP_S)):
        raise ValueError(f"switch_s must be 0 to 3 seconds in steps of {STEP_S}")
    for name in ("development", "validation"):
        _check_names(getattr(config, name), name)
    for name in ("development_seeds", "validation_seeds"):
        seeds = getattr(config, name)
        if not seeds or len(seeds) > 4 or len(set(seeds)) != len(seeds):
            raise ValueError(f"{name} needs one to four different seeds")
        for seed in seeds:
            _check_int(seed, name, 0, 10**6)
    if set(config.development) & set(config.validation):
        raise ValueError("Validation scenarios must be different from development scenarios")
    return config


def _check_int(value, name: str, low: int, high: int) -> None:
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} must be a whole number from {low} to {high}")


def _check_names(names: tuple, label: str) -> None:
    if not names or len(names) > 4 or len(set(names)) != len(names):
        raise ValueError(f"{label} needs one to four different scenarios")
    for name in names:
        if name not in SCENARIOS or name in DIAGNOSTICS:
            raise ValueError(f"{label}: {name!r} is not a race scenario")


def development_set(config: RaceConfig) -> list:
    return [fixture(name, seed) for name in config.development for seed in config.development_seeds]


def validation_set(config: RaceConfig) -> list:
    return [fixture(name, seed) for name in config.validation for seed in config.validation_seeds]


def context(config: RaceConfig) -> dict:
    """What must match before a saved run can be continued.

    The fingerprint covers the full fixture records, the switch time, the
    mock timings and the allowed settings, so a changed fixture is noticed
    even when its name is the same.
    """
    inputs = {
        "development": [asdict(s) for s in development_set(config)],
        "validation": [asdict(s) for s in validation_set(config)],
        "switch_s": config.switch_s,
        "timings": {"step_s": STEP_S, "work_s": {k.value: v for k, v in WORK_S.items()},
                    "deadline_s": DEADLINE_S},
        "genes": {k: list(v) for k, v in GENES.items()},
    }
    text = json.dumps(inputs, sort_keys=True)
    return {"model": MODEL_VERSION, "objective": OBJECTIVE,
            "fixtures": hashlib.sha256(text.encode()).hexdigest()[:16]}


# --- Validation gate ---

def validation_check(candidate: dict, incumbent: dict) -> tuple:
    """Return (passed, reason). Runs are paired by scenario key.

    1. Every validation run the incumbent resolved must also be resolved.
    2. The overall validation rank must be the same or better.
    """
    new_runs = {run["scenario"]: run for run in candidate["runs"]}
    for old in incumbent["runs"]:
        new = new_runs[old["scenario"]]
        if is_success(old) and not is_success(new):
            return False, (f"lost an incumbent success on {old['scenario']}: {new['outcome']} at "
                           f"{new['elapsed_s']} s with unresolved {new['unresolved_incidents'] or 'none'}")
    if rank(candidate) > rank(incumbent):
        return False, ("validation result is worse: " + describe(candidate)
                       + " against the incumbent's " + describe(incumbent))
    return True, ("kept every incumbent validation success and matched or improved the result: "
                  + describe(candidate) + " against " + describe(incumbent))


def describe(score: dict) -> str:
    time = score["mean_elapsed_s"]
    shown = "no successes" if time is None else f"mean {time:.2f} s"
    return f"{score['successes']}/{len(score['runs'])} resolved, {shown}, {score['role_changes']} role changes"
