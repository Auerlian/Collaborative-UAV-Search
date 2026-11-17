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
    WORK_S, StrategySettings, evaluate, fixture, genome, is_success, parse_settings, race,
    race_trace, rank,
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


# --- Breeding ---

def random_genes(rng: Random) -> dict:
    return {key: rng.choice(values) for key, values in GENES.items()}


def child_genes(parents: list, rng: Random) -> tuple:
    """Mix two parents gene by gene, then change one gene. Returns (genes, parent IDs)."""
    first, second = rng.sample(parents, 2) if len(parents) > 1 else (parents[0], parents[0])
    genes = {}
    for key in GENES:
        genes[key] = rng.choice((first, second))["settings"][key]
    key = rng.choice(list(GENES))
    genes[key] = rng.choice([value for value in GENES[key] if value != genes[key]])
    return genes, sorted({first["id"], second["id"]})


class Search:
    """One experiment's state: the candidates raced so far and the record being built."""

    def __init__(self, config: RaceConfig, record: dict, cancel: Event | None, progress) -> None:
        self.config = config
        self.record = record
        self.cancel = cancel
        self.progress = progress
        self.rng = Random(config.seed)
        self.development = development_set(config)
        self.by_genome = {}  # Canonical genome -> candidate dict, so each behaviour races once.

    def check_stop(self) -> None:
        if self.cancel is not None and self.cancel.is_set():
            raise InterruptedError("experiment stopped")

    def add(self, settings: StrategySettings, generation: int, source: str,
            parents=()) -> dict | None:
        """Race a new candidate on the development set. Returns None for a duplicate."""
        key = genome(settings)
        if key in self.by_genome:
            return None
        self.check_stop()
        candidate = {"id": f"g{generation}-c{len(self.record['candidates']) + 1}",
                     "generation": generation, "source": source, "parents": list(parents),
                     "settings": asdict(settings)}
        score = evaluate(settings, self.development, self.config.switch_s, self.cancel)
        candidate["development"] = score
        self.record["races_run"] += len(self.development)
        self.by_genome[key] = candidate
        self.record["candidates"].append(candidate)
        if self.progress is not None:
            self.progress(self.record)
        return candidate

    def ranked(self) -> list:
        return sorted(self.record["candidates"], key=lambda c: (rank(c["development"]), c["id"]))

    def first_generation(self, starters: list) -> list:
        """The starting strategies, then random settings until the population is full."""
        new = []
        for item in starters:
            candidate = self.add(*item)
            if candidate:
                new.append(candidate)
        for proposal in self.record["proposals"]:
            settings = parse_settings(proposal["settings"])
            proposal["candidate"] = self.by_genome[genome(settings)]["id"]
        tries = 0
        while len(new) < self.config.population and tries < 50:
            tries += 1
            genes = random_genes(self.rng)
            settings = StrategySettings(f"random {len(self.record['candidates']) + 1}", **genes)
            candidate = self.add(settings, 0, "random")
            if candidate:
                new.append(candidate)
        return new

    def next_generation(self, generation: int) -> list:
        """Children of the two best candidates so far. The parents stay on the leaderboard."""
        parents = self.ranked()[:2]
        new, tries = [], 0
        while len(new) < self.config.population and tries < 20 * self.config.population:
            tries += 1
            genes, parent_ids = child_genes(parents, self.rng)
            settings = StrategySettings(f"child {len(self.record['candidates']) + 1}", **genes)
            candidate = self.add(settings, generation, "child", parent_ids)
            if candidate:
                new.append(candidate)
        return new

    def log_generation(self, generation: int, new: list) -> None:
        leader = self.ranked()[0]
        scenario = self.development[0]
        lanes = []
        for label, settings in (("fixed", FIXED_BASELINE), ("dynamic", DYNAMIC_BASELINE),
                                ("leader", parse_settings(leader["settings"]))):
            lane = race_trace(settings, scenario, self.config.switch_s, self.cancel)
            lane["label"] = label
            lanes.append(lane)
            self.record["races_run"] += 1
        self.record["generation_replays"].append({
            "generation": generation, "scenario": asdict(scenario), "lanes": lanes,
        })
        self.record["generations"].append({
            "generation": generation, "new_candidates": [c["id"] for c in new],
            "leader": leader["id"], "leader_result": describe(leader["development"]),
            "leader_runs": leader["development"]["runs"],
            "note": "" if new else "no unused children found within the retry limit",
        })
        if self.progress is not None:
            self.progress(self.record)


def run_experiment(config: RaceConfig, incumbent: StrategySettings = DYNAMIC_BASELINE,
                   proposals=(), parent_run: str | None = None, cancel: Event | None = None,
                   progress=None) -> dict:
    """Run one bounded experiment and return its record (also when stopped early).

    `proposals` is a list of (StrategySettings, hypothesis text), already
    checked by load_proposal. They race exactly like bred candidates.
    """
    if len(proposals) > MAX_PROPOSALS:
        raise ValueError(f"At most {MAX_PROPOSALS} proposals per run")
    config = parse_config(asdict(config))
    incumbent = parse_settings(asdict(incumbent))
    starters = [(incumbent, 0, "incumbent"), (FIXED_BASELINE, 0, "baseline"),
                (DYNAMIC_BASELINE, 0, "baseline")]
    for settings, hypothesis in proposals:
        settings = parse_settings(asdict(settings))
        if not isinstance(hypothesis, str) or len(hypothesis) > 1000:
            raise ValueError("Proposal rationale must be text up to 1000 characters")
        starters.append((settings, 0, "proposal"))
    required = len({genome(item[0]) for item in starters})
    if required > config.population:
        raise ValueError(f"Population needs at least {required} slots for the baselines, "
                         "incumbent and unique proposals")
    record = new_record(config, incumbent, proposals, parent_run)
    search = Search(config, record, cancel, progress)
    try:
        new = search.first_generation(starters)
        search.log_generation(0, new)
        for generation in range(1, config.generations + 1):
            new = search.next_generation(generation)
            search.log_generation(generation, new)
            if not new:
                break
        decide(search, incumbent)
        record["diagnostics"] = evaluate(incumbent_settings(record), [fixture(n, 0) for n in DIAGNOSTICS],
                                         config.switch_s, cancel)
        record["races_run"] += len(DIAGNOSTICS)
        record["status"] = "complete"
    except (InterruptedError, KeyboardInterrupt):
        record["status"] = "stopped"
        record["selected_strategy"] = asdict(incumbent)
        record["selected_from"] = "incumbent"
        record["decision_summary"] = "Kept the incumbent because the experiment stopped."
        for decision in record["decisions"]:
            if decision["accepted"]:
                decision["accepted"] = False
                decision["reason"] = "Validation passed, but the experiment stopped before promotion was applied."
        record["stop_note"] = "Stopped early. Partial results are kept; the current strategy is unchanged."
    if progress is not None:
        progress(record)
    return record


def new_record(config: RaceConfig, incumbent: StrategySettings, proposals, parent_run) -> dict:
    proposal_records = [{"settings": asdict(settings), "hypothesis": text, "candidate": None}
                        for settings, text in proposals]
    run_text = json.dumps([asdict(config), asdict(incumbent), proposal_records,
                           parent_run], sort_keys=True)
    return {
        "format": FORMAT,
        "run_id": hashlib.sha256(run_text.encode()).hexdigest()[:12],
        "status": "running",
        "config": asdict(config),
        "context": context(config),
        "parent_run": parent_run,
        "incumbent": asdict(incumbent),
        "development_scenarios": [s.key for s in development_set(config)],
        "validation_scenarios": [s.key for s in validation_set(config)],
        "candidates": [],
        "proposals": proposal_records,
        "generations": [],
        "generation_replays": [],
        "decisions": [],
        "selected_strategy": None,
        "selected_from": None,
        "races_run": 0,
        "validation_note": VALIDATION_NOTE,
        "limits": LIMITS,
    }


def incumbent_settings(record: dict) -> StrategySettings:
    return parse_settings(record["selected_strategy"])


def decide(search: Search, incumbent: StrategySettings) -> None:
    """Validate the best few candidates and the proposals, then keep or replace the incumbent."""
    record, config = search.record, search.config
    validation = validation_set(config)
    current = search.by_genome[genome(incumbent)]
    current_rank = rank(current["development"])
    incumbent_validation = evaluate(incumbent, validation, config.switch_s, search.cancel)
    record["races_run"] += len(validation)
    record["incumbent_validation"] = incumbent_validation
    better = [c for c in search.ranked()
              if rank(c["development"]) < current_rank and c is not current]
    chosen = better[:config.finalists]
    for proposal in record["proposals"]:
        candidate = search.by_genome[genome(parse_settings(proposal["settings"]))]
        if candidate not in chosen:
            chosen.append(candidate)
    selected = None
    for candidate in sorted(chosen, key=lambda c: (rank(c["development"]), c["id"])):
        decision = {"candidate": candidate["id"], "source": candidate["source"],
                    "development": describe(candidate["development"]),
                    "incumbent_development": describe(current["development"])}
        if candidate is current or rank(candidate["development"]) >= current_rank:
            decision.update(accepted=False, reason="not better than the incumbent on the development scenarios")
            record["decisions"].append(decision)
            continue
        search.check_stop()
        settings = parse_settings(candidate["settings"])
        score = evaluate(settings, validation, config.switch_s, search.cancel)
        record["races_run"] += len(validation)
        passed, reason = validation_check(score, incumbent_validation)
        decision.update(validation=score, validation_passed=passed, accepted=passed and selected is None)
        if passed and selected is not None:
            reason += f"; not used because {selected['id']} ranked higher in development"
        decision["reason"] = ("Accepted: " if decision["accepted"] else "Rejected: ") + reason
        record["decisions"].append(decision)
        if decision["accepted"]:
            selected = candidate
    if selected is None:
        record["selected_strategy"] = asdict(incumbent)
        record["selected_from"] = "incumbent"
        record["decision_summary"] = "Kept the incumbent: no candidate passed both checks."
    else:
        record["selected_strategy"] = selected["settings"]
        record["selected_from"] = selected["id"]
        record["decision_summary"] = f"Replaced the incumbent with {selected['id']}."


# --- Saved runs, continuation, proposals and replay ---

def save_run(record: dict, path: Path) -> None:
    """Write the record through a temporary file so a crash never leaves half a file."""
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def load_run(path: Path) -> dict:
    record = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(record, dict) or record.get("format") != FORMAT:
        raise ValueError(f"{path} is not a {FORMAT} file")
    return record


def continuation(previous: dict, config: RaceConfig) -> StrategySettings:
    """The strategy to start from, if the saved run is complete and comparable."""
    if previous.get("status") != "complete":
        raise ValueError(f"Run {previous.get('run_id')} is {previous.get('status')}; only a complete run can be continued")
    now = context(config)
    for key in ("model", "objective", "fixtures"):
        if previous["context"].get(key) != now[key]:
            raise ValueError(f"Run {previous['run_id']} has a different {key} "
                             f"({previous['context'].get(key)} vs {now[key]}); its results are not comparable")
    return parse_settings(previous["selected_strategy"])


def load_proposal(path: Path) -> tuple:
    """Read proposed settings (for example from a local LLM) as plain data.

    Only the five supported settings, a name and a rationale are allowed. The
    rationale is kept as a hypothesis to test; it never changes a rule and
    nothing in the file is run as code.
    """
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: a proposal must be a JSON object")
    rationale = data.get("rationale", "")
    if not isinstance(rationale, str) or len(rationale) > 1000:
        raise ValueError(f"{path}: rationale must be text up to 1000 characters")
    settings = {key: value for key, value in data.items() if key != "rationale"}
    settings.setdefault("name", path.stem)
    return parse_settings(settings), rationale


def replay(record: dict, generation: int | None = None) -> list:
    """Print a saved generation timeline, or rerun the final strategy comparison."""
    config = parse_config(record["config"])
    if context(config) != record["context"]:
        raise ValueError("This saved run was made with different fixtures or model; it cannot be replayed")
    if generation is not None:
        return generation_timeline(record, generation)
    selected = parse_settings(record["selected_strategy"])
    lanes = [("fixed", FIXED_BASELINE), ("dynamic", DYNAMIC_BASELINE), ("selected", selected)]
    lines = []
    for scenario in development_set(config) + validation_set(config):
        parts = []
        for label, settings in lanes:
            run = race(settings, scenario, config.switch_s)
            parts.append(f"{label} {run['outcome']} {run['elapsed_s']:.1f}s {run['role_changes']} changes")
        lines.append(f"{scenario.key:<20} " + " | ".join(parts))
    saved = next((c for c in record["candidates"] if c["settings"] == record["selected_strategy"]), None)
    if saved is not None:
        again = evaluate(selected, development_set(config), config.switch_s)
        lines.append("selected strategy development results match the saved run: "
                     + str(again["runs"] == saved["development"]["runs"]))
    return lines


def generation_timeline(record: dict, generation: int) -> list:
    """Read the saved events in time order, with the strategy lane beside each event."""
    saved = next((item for item in record.get("generation_replays", [])
                  if item["generation"] == generation), None)
    if saved is None:
        raise ValueError(f"No saved replay for generation {generation}")
    lines = [f"Saved generation {generation} on {saved['scenario']['name']}"]
    timeline = []
    for lane in saved["lanes"]:
        for event in lane["events"]:
            timeline.append((event["time_s"], lane["label"], event))
    timeline.sort(key=lambda item: (item[0], item[1]))
    for time, label, event in timeline:
        details = {key: value for key, value in event.items() if key not in ("time_s", "event")}
        lines.append(f"{time:5.1f}s {label:<7} {event['event']} {json.dumps(details, sort_keys=True)}")
    return lines


def summary(record: dict) -> list:
    lines = [f"run {record['run_id']} status {record['status']} ({record['races_run']} mock races)"]
    for candidate in sorted(record["candidates"], key=lambda c: (rank(c["development"]), c["id"]))[:5]:
        lines.append(f"  {candidate['id']:<7} {candidate['source']:<9} {describe(candidate['development'])}"
                     f"  parents {candidate['parents'] or '-'}")
    for decision in record["decisions"]:
        lines.append(f"  decision {decision['candidate']}: {decision['reason']}")
    lines.append(f"  selected: {record['selected_from']} {record['selected_strategy']}")
    if record.get("stop_note"):
        lines.append("  " + record["stop_note"])
    return lines


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seed", type=int, default=RaceConfig.seed)
    parser.add_argument("--generations", type=int, default=RaceConfig.generations)
    parser.add_argument("--population", type=int, default=RaceConfig.population)
    parser.add_argument("--finalists", type=int, default=RaceConfig.finalists)
    parser.add_argument("--switch-s", type=float, default=RaceConfig.switch_s)
    parser.add_argument("--proposal", type=Path, action="append", default=[],
                        help="JSON file with proposed settings and a rationale (may repeat)")
    parser.add_argument("--continue-from", type=Path, help="Start from a complete saved run's strategy")
    parser.add_argument("--out", type=Path, help="Where to save this run as JSON")
    parser.add_argument("--replay", type=Path, help="Re-race a saved run's strategies and print them")
    parser.add_argument("--generation", type=int, help="With --replay, print this saved generation's events")
    args = parser.parse_args(argv)
    print("MOCK RACES: hand-written fixtures, executor and operator. No ROS or real UAV.")
    try:
        if args.replay:
            for line in replay(load_run(args.replay), args.generation):
                print(line)
            return 0
        if args.generation is not None:
            raise ValueError("--generation needs --replay")
        config = parse_config({"seed": args.seed, "generations": args.generations,
                               "population": args.population, "finalists": args.finalists,
                               "switch_s": args.switch_s})
        incumbent, parent = DYNAMIC_BASELINE, None
        if args.continue_from:
            if args.out and args.out.resolve() == args.continue_from.resolve():
                raise ValueError("--out must be a new file; the earlier run is not rewritten")
            previous = load_run(args.continue_from)
            incumbent, parent = continuation(previous, config), previous["run_id"]
        proposals = [load_proposal(path) for path in args.proposal]
        record = run_experiment(config, incumbent, proposals, parent)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    for line in summary(record):
        print(line)
    if args.out:
        save_run(record, args.out)
        print(f"saved {args.out}")
    return 0 if record["status"] == "complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
