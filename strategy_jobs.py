"""Background strategy races, using the lab server's Thread/Event/save pattern.

The team checkout runs its own scheduler and records. The original HTML lab
keeps its existing runner and saved runs. This module has no web interface.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict
from pathlib import Path
from threading import Event, Lock, Thread
from uuid import uuid4

from strategy_race import DYNAMIC_BASELINE
from strategy_search import continuation, load_run, new_record, parse_config, run_experiment, save_run


class StrategyJobs:
    """Run one experiment at a time and save completed or stopped results."""

    def __init__(self, directory: Path):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.lock = Lock()
        self.current = None
        self.cancel = Event()
        self.worker_thread = None

    def read(self, run_id: str) -> dict:
        if len(run_id) != 32 or any(c not in "0123456789abcdef" for c in run_id):
            raise ValueError("Invalid run ID")
        with self.lock:
            if self.current and self.current["id"] == run_id:
                return deepcopy(self.current)
        return load_run(self.directory / f"{run_id}.json")

    def start(self, config, proposals=(), previous: str | None = None) -> str:
        config = parse_config(asdict(config))
        incumbent, parent = DYNAMIC_BASELINE, None
        if previous is not None:
            saved = self.read(previous)
            incumbent, parent = continuation(saved, config), saved["run_id"]
        with self.lock:
            if self.current and self.current["status"] == "running":
                raise RuntimeError("An experiment is running. Stop it before starting another.")
            run_id = uuid4().hex
            self.current = {**new_record(config, incumbent, proposals, parent), "id": run_id}
            self.cancel = Event()
            self.worker_thread = Thread(target=self.worker,
                                        args=(run_id, config, incumbent, proposals, parent, self.cancel))
            self.worker_thread.start()
        return run_id

    def stop(self) -> None:
        with self.lock:
            self.cancel.set()

    def worker(self, run_id, config, incumbent, proposals, parent, cancel) -> None:
        def publish(record):
            with self.lock:
                # A terminal result becomes visible only after its file is saved.
                self.current.update(deepcopy(record))
                self.current["status"] = "running"

        try:
            result = run_experiment(config, incumbent, proposals, parent, cancel, publish)
        except Exception as error:
            result = {**self.current, "status": "error", "error": f"{type(error).__name__}: {error}"}
        with self.lock:
            result = {**result, "id": run_id}
            try:
                save_run(result, self.directory / f"{run_id}.json")
            except OSError as error:
                result.update(status="error", error=f"Could not save run: {error}")
            self.current = result
