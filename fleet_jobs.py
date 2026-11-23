"""Background fleet-plan evolutions for Mission Control's Coordination page.

One evolution runs at a time in a thread (its missions run in worker processes, see fleet_evolution.Evaluator).
The live record is readable while it runs; finished, stopped and failed runs are saved as JSON under
mission_runs/evolution/.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import fields
import json
from pathlib import Path
import re
from threading import Event, Lock, Thread
import time
from uuid import uuid4

import fleet_evolution as fe
import fleet_sim as fs

RUN_ID = re.compile(r"[0-9a-f]{32}")


def parse_config(data: object) -> fe.EvolutionConfig:
    """An EvolutionConfig from the page's JSON, refusing unknown or out-of-range settings."""
    if not isinstance(data, dict):
        raise ValueError("config must be an object")
    names = {f.name for f in fields(fe.EvolutionConfig)}
    unknown = set(data) - names
    if unknown:
        raise ValueError(f"unknown settings: {', '.join(sorted(unknown))}")
    return fe.EvolutionConfig(**data).check()


class FleetJobs:
    def __init__(self, directory: Path, workers: int | None = None):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.workers = workers
        self.lock = Lock()
        self.current = None
        self.cancel = Event()

    def start(self, config: fe.EvolutionConfig) -> str:
        with self.lock:
            if self.current and self.current["state"] == "running":
                raise RuntimeError("An evolution is running. Stop it before starting another.")
            run_id = uuid4().hex
            self.current = {"id": run_id, "state": "running", "created": time.time(), "config": config.__dict__,
                            "generations": []}
            self.cancel = Event()
            Thread(target=self._work, args=(run_id, config, self.cancel), daemon=True).start()
        return run_id

    def stop(self) -> None:
        self.cancel.set()

    def _work(self, run_id, config, cancel) -> None:
        def publish(record):
            with self.lock:
                if self.current and self.current["id"] == run_id:
                    created = self.current["created"]
                    self.current = {**deepcopy(record), "id": run_id, "created": created,
                                    "state": "running" if record["state"] in ("running", "finished", "stopped")
                                    else record["state"]}

        try:
            record = fe.evolve(config, publish, cancel, workers=self.workers)
        except Exception as error:  # noqa: BLE001 - shown on the page and saved
            with self.lock:
                record = {**(self.current or {}), "state": "failed", "error": f"{type(error).__name__}: {error}"}
        with self.lock:
            record = {**record, "id": run_id, "created": self.current.get("created", time.time())}
            try:
                (self.directory / f"{run_id}.json").write_text(json.dumps(record))
            except OSError as error:
                record.update(state="failed", error=f"Could not save the run: {error}")
            self.current = record   # terminal state visible only once saved

    def read(self, run_id: str) -> dict:
        if not RUN_ID.fullmatch(run_id or ""):
            raise ValueError("Invalid run ID")
        with self.lock:
            if self.current and self.current["id"] == run_id:
                return deepcopy(self.current)
        path = self.directory / f"{run_id}.json"
        if not path.is_file():
            raise FileNotFoundError(run_id)
        record = json.loads(path.read_text())
        if record.get("format") != fe.FORMAT:
            raise ValueError("This run was saved by an older version of the model; evolve again")
        return record

    def list(self) -> list:
        out = []
        with self.lock:
            current = deepcopy(self.current) if self.current else None
        if current and current["state"] == "running":
            out.append(current)
        for path in sorted(self.directory.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)[:30]:
            try:
                record = json.loads(path.read_text())
            except (OSError, ValueError):
                continue
            if current and record.get("id") == current["id"] and current["state"] == "running":
                continue
            if record.get("format") not in (None, fe.FORMAT) or (record.get("best") and "profiles" not in record["best"]["plan"]):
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
        return fe.replay(fs.FleetPlan.from_dict(plan), seed, config["hazards"], config["difficulty"])
