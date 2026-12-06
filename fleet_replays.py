"""Read and replay saved fleet experiments. Plans are no longer generated here."""
from __future__ import annotations

import json
from pathlib import Path
import re

RUN_ID = re.compile(r"[0-9a-f]{32}")
FORMAT = "fleet-evolution-v3"


class FleetReplays:
    def __init__(self, directory: Path):
        self.directory = directory

    def read(self, run_id: str) -> dict:
        if not RUN_ID.fullmatch(run_id or ""):
            raise ValueError("Invalid run ID")
        path = self.directory / f"{run_id}.json"
        if not path.is_file():
            raise FileNotFoundError(run_id)
        record = json.loads(path.read_text())
        if record.get("format") != FORMAT:
            raise ValueError("This run uses an unsupported fleet model")
        return record

    def list(self) -> list:
        out = []
        for path in sorted(self.directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)[:30]:
            try:
                record = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            if record.get("format") not in (None, FORMAT) or (record.get("best") and "profiles" not in record["best"]["plan"]):
                continue    # saved by an older model; its plans cannot be replayed
            out.append(record)
        return [{"id": r.get("id"), "state": r.get("state"), "created": r.get("created"), "config": r.get("config"),
                 "generations": len(r.get("generations", [])),
                 "best_val": (r.get("best") or {}).get("val", {}).get("score"),
                 "beats_baselines": (r.get("best") or {}).get("beats_baselines")} for r in out]

    def replay(self, run_id: str, which: str, seed: int) -> dict:
        """A traced mission of the run's winner (or a baseline) on one of its maps, or any map seed."""
        record = self.read(run_id)
        if which == "best":
            if not record.get("best"):
                raise RuntimeError("This run has no winner yet")
            plan = record["best"]["plan"]
        elif which.startswith("generation:"):
            try:
                plan = record["generations"][int(which.split(":", 1)[1])]["plan"]
            except (IndexError, KeyError, ValueError) as error:
                raise ValueError("Unknown generation") from error
        elif which in record.get("baselines", {}):
            plan = record["baselines"][which]["plan"]
        else:
            raise ValueError("Unknown plan")
        if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed < 2 ** 31:
            raise ValueError("Invalid map seed")
        config = record["config"]
        import fleet_sim
        import fleet_testmaps

        plan = fleet_sim.FleetPlan.from_dict(plan)
        settings = fleet_testmaps.gw.Settings(detail="basic", target_difficulty=config["difficulty"])
        test_map = fleet_testmaps.build(seed, config["hazards"], settings)
        return {"map": test_map.summary(), "result": fleet_sim.simulate(plan, test_map, trace=True),
                "plan": plan.to_dict()}
