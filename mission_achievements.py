"""Badges for Mission Control's mission-select screen, earned from real results in mission_runs/.

Every badge is computed from files the demos write: launch folders (mission_runs/launches/<demo>-<action>-...),
mission records (mission_runs/missions/<run>/mission.json), live recordings (.../live/frames.jsonl), saved
evolution runs and generated worlds. Nothing is stored; nothing is awarded by hand.
"""
from __future__ import annotations

import json
from pathlib import Path
import re

LAUNCH = re.compile(r"(?P<demo>[a-z0-9_]+?)-(?P<action>[a-z_]+)-\d{8}T\d{6}-[0-9a-f]{4}")
DEMOS = ("world", "vision", "search", "slam", "px4", "coordination", "combined")


def _launch_counts(launches: Path) -> dict:
    counts = {demo: 0 for demo in DEMOS}
    if launches.is_dir():
        for folder in launches.iterdir():
            match = LAUNCH.fullmatch(folder.name)
            if not match:
                continue
            demo = match["demo"]
            demo = "search" if demo == "search_generated" else demo
            if demo in counts:
                counts[demo] += 1
    return counts


def _last_line(path: Path) -> dict | None:
    """The last JSON line of a file, read from its end (recordings grow to megabytes)."""
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 65536))
            lines = [line for line in f.read().splitlines() if line.strip()]
        return json.loads(lines[-1]) if lines else None
    except (OSError, ValueError, IndexError):
        return None


def mission_results(missions: Path) -> list:
    """One summary per mission record: rooms searched, crashes, mission time, targets found (if recorded live)."""
    out = []
    if not missions.is_dir():
        return out
    for folder in sorted(missions.iterdir()):
        try:
            record = json.loads((folder / "mission.json").read_text())
        except (OSError, ValueError):
            continue
        tasks = record.get("tasks") or []
        done = sum(t.get("status") == "completed" for t in tasks)
        incidents = ((record.get("mission_control") or {}).get("incidents")) or []
        crashes = sum("crash" in str(i.get("why", "")) for i in incidents)
        last = _last_line(folder / "live" / "frames.jsonl")
        targets = (last or {}).get("targets") or {}
        # Older recordings miss the mission's last moment (the last target is confirmed as it ends): when the
        # final live state (state.json) is the finished mission's, its targets are the result
        try:
            final = json.loads((folder / "live" / "state.json").read_text()) if last is not None else None
        except (OSError, ValueError):
            final = None
        if final and final.get("finished") and final.get("run_id") == last.get("run_id") and final.get("targets"):
            targets = final["targets"]
        out.append({"run": folder.name, "finished": bool(record.get("finished")), "rooms": len(tasks), "searched": done,
                    "crashes": crashes, "incidents": len(incidents), "mission_t": record.get("t"),
                    "recorded": last is not None, "targets_total": targets.get("total"),
                    "targets_found": targets.get("found_count"), "targets_matched": targets.get("matched_count")})
    return out


def achievements(runs: Path) -> dict:
    counts = _launch_counts(runs / "launches")
    missions = mission_results(runs / "missions")
    evolutions = len(list((runs / "evolution").glob("*.json"))) if (runs / "evolution").is_dir() else 0
    worlds = len(list((runs / "worlds").glob("*.sdf"))) if (runs / "worlds").is_dir() else 0
    full = [m for m in missions if m["finished"] and m["rooms"] and m["searched"] == m["rooms"]]
    clean = [m for m in full if m["crashes"] == 0]
    found = [m for m in missions if (m["targets_found"] or 0) > 0]
    all_found = [m for m in missions if m["targets_total"] and (m["targets_matched"] or 0) >= m["targets_total"]]
    fast = [m for m in full if (m["mission_t"] or 1e9) <= 600]
    best = max(missions, key=lambda m: (m["searched"] / max(1, m["rooms"]), m["rooms"], -m["crashes"],
                                         -(m["mission_t"] or 1e9)), default=None)

    def badge(key, title, text, earned, detail=""):
        return {"id": key, "title": title, "text": text, "earned": bool(earned), "detail": detail}

    def first(demo, title):
        n = counts.get(demo, 0)
        return badge(f"{demo}-first", title, "Launch it once", n >= 1, f"{n} launch{'es' if n != 1 else ''}")

    def veteran(demo):
        n = counts.get(demo, 0)
        return badge(f"{demo}-veteran", "Veteran", "Launch it five times", n >= 5, f"{n}/5")

    return {
        "launches": counts,
        "missions": missions[-50:],
        "best_mission": best,
        "badges": {
            "world": [first("world", "World builder"), badge("world-worlds", "Cartographer", "Generate 3 worlds",
                                                             worlds >= 3, f"{worlds}/3"), veteran("world")],
            "vision": [first("vision", "Eyes open"), veteran("vision")],
            "search": [first("search", "First sweep"), veteran("search")],
            "slam": [first("slam", "First map"), veteran("slam")],
            "px4": [first("px4", "Lift-off"), veteran("px4")],
            "coordination": [badge("coordination-first", "Evolver", "Evolve one fleet plan", evolutions >= 1,
                                   f"{evolutions} run{'s' if evolutions != 1 else ''}"),
                             badge("coordination-ten", "Natural selection", "Evolve 10 fleet plans", evolutions >= 10,
                                   f"{evolutions}/10")],
            "combined": [first("combined", "Fleet launch"),
                         badge("combined-full", "Full sweep", "Search every room in one mission", full,
                               f"{len(full)} mission{'s' if len(full) != 1 else ''}"),
                         badge("combined-clean", "Untouchable", "Search every room with no crash", clean,
                               f"{len(clean)} mission{'s' if len(clean) != 1 else ''}"),
                         badge("combined-speed", "Speed run", "Search every room within 10 min of mission time", fast,
                               f"{len(fast)} mission{'s' if len(fast) != 1 else ''}"),
                         badge("combined-found", "Target hunter", "Confirm a target with the YOLO detector", found,
                               f"{len(found)} mission{'s' if len(found) != 1 else ''}"),
                         badge("combined-all", "Nothing missed", "Find every target in one mission", all_found,
                               f"{len(all_found)} mission{'s' if len(all_found) != 1 else ''}")],
        },
    }
