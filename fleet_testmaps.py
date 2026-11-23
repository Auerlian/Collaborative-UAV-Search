"""Test maps for evolving fleet plans: generated-world layouts plus injected hazards.

A test map is the same layout that `generate_world.py` turns into a Gazebo world for a seed (rooms, room types,
doors, furniture, targets, drone spawns), reduced to what a fast mission simulation needs, plus hazards that the
generator does not make:

- hazard rooms (smoke, fire, unstable structure) with a level 1-3: a drone may enter only if its hazard tolerance
  is at least that level, and the longer and faster it flies inside, the likelier it crashes;
- blocked doors (debris) that close a doorway, chosen so every room stays reachable.

Hazards come from their own seeded stream, so the layout of a seed is exactly the Gazebo world of that seed.
No ROS or Gazebo is needed.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import heapq
import math
import random

import generate_world as gw

HAZARD_LEVELS = {"none": 0.0, "some": 0.25, "many": 0.45}   # share of rooms (not the start room) with a hazard
BLOCKED_DOOR_SHARE = {"none": 0.0, "some": 0.12, "many": 0.2}


@dataclass(frozen=True)
class Room:
    id: int
    type: str
    x: float
    y: float
    w: float
    h: float
    furniture: int           # pieces of furniture: more clutter means more viewpoints and more collision risk
    hazard: int = 0          # 0 none, 1-3 rising danger

    @property
    def area(self) -> float:
        return self.w * self.h

    @property
    def centre(self) -> tuple:
        return (self.x + self.w / 2, self.y + self.h / 2)


@dataclass(frozen=True)
class Door:
    a: int
    b: int
    x: float
    y: float
    blocked: bool = False


COVERS = ("open", "near", "hidden")   # free floor; within NEAR_FURNITURE_M of furniture; on, in or under it
NEAR_FURNITURE_M = 0.6


@dataclass(frozen=True)
class Target:
    room: int
    x: float
    y: float
    cover: str               # one of COVERS: the closer to furniture, the closer a drone must get to see it


@dataclass
class TestMap:
    seed: int
    rooms: list
    doors: list
    targets: list
    spawns: list             # [(x, y, room)]
    width: float
    depth: float
    hazards: str
    # Shortest door routes between rooms: (cost in metres, [door indices]); filled by routes().
    _routes: dict = field(default_factory=dict, repr=False)

    @property
    def start_room(self) -> int:
        return self.spawns[0][2]

    def neighbours(self, room: int) -> list:
        """(other room, door index) for every open door of a room."""
        out = []
        for i, d in enumerate(self.doors):
            if not d.blocked and room in (d.a, d.b):
                out.append((d.b if d.a == room else d.a, i))
        return out

    def route(self, a: int, b: int) -> tuple:
        """(metres, [door indices]) of the shortest open-door route from room a's centre to room b's centre."""
        key = (a, b)
        if key not in self._routes:
            self._routes[key] = self._dijkstra(a, b)
        return self._routes[key]

    def _dijkstra(self, a: int, b: int) -> tuple:
        if a == b:
            return 0.0, []
        start = self.rooms[a].centre
        # Nodes are doors; the cost to reach a door is the walking distance from a's centre.
        best = {}
        heap = []
        for _, door in self.neighbours(a):
            d = self.doors[door]
            cost = math.dist(start, (d.x, d.y))
            heapq.heappush(heap, (cost, door, (door,)))
        goal = self.rooms[b].centre
        found = (math.inf, [])
        while heap:
            cost, door, path = heapq.heappop(heap)
            if best.get(door, math.inf) <= cost:
                continue
            best[door] = cost
            d = self.doors[door]
            for room in (d.a, d.b):
                if room == b:
                    total = cost + math.dist((d.x, d.y), goal)
                    if total < found[0]:
                        found = (total, list(path))
                for _, nxt in self.neighbours(room):
                    if nxt != door:
                        n = self.doors[nxt]
                        heapq.heappush(heap, (cost + math.dist((d.x, d.y), (n.x, n.y)), nxt, path + (nxt,)))
        return found

    def summary(self) -> dict:
        """JSON-ready map for the page: rooms, doors, targets, spawns and hazards."""
        return {"seed": self.seed, "width": self.width, "depth": self.depth, "hazards": self.hazards,
                "rooms": [asdict(r) for r in self.rooms], "doors": [asdict(d) for d in self.doors],
                "targets": [asdict(t) for t in self.targets],
                "spawns": [list(s) for s in self.spawns]}


def connected(rooms: int, doors: list) -> bool:
    seen, todo = {0}, [0]
    while todo:
        r = todo.pop()
        for d in doors:
            if not d.blocked and r in (d.a, d.b):
                other = d.b if d.a == r else d.a
                if other not in seen:
                    seen.add(other)
                    todo.append(other)
    return len(seen) == rooms


def build(seed: int, hazards: str = "some", settings: gw.Settings | None = None) -> TestMap:
    """The test map for a generator seed: its real layout plus hazards from a separate seeded stream."""
    if hazards not in HAZARD_LEVELS:
        raise ValueError(f"hazards must be one of {', '.join(HAZARD_LEVELS)}")
    settings = settings or gw.Settings(detail="basic")
    rooms, types, _walls, doors, furniture, targets, spawns, _decor, _notes = gw.generate(seed, settings, False)
    start = spawns[0].room
    rng = random.Random(f"{seed}:hazards:{hazards}")
    levels = [0] * len(rooms)
    for i in range(len(rooms)):
        if i != start and rng.random() < HAZARD_LEVELS[hazards]:
            levels[i] = rng.choice((1, 1, 2, 2, 3))
    room_list = [Room(i, t, r.x, r.y, r.w, r.h, len(furniture[i]), levels[i])
                 for i, (r, t) in enumerate(zip(rooms, types))]
    door_list = [Door(d.a, d.b, d.coord if d.axis == "x" else d.centre, d.centre if d.axis == "x" else d.coord)
                 for d in doors]
    order = list(range(len(door_list)))
    rng.shuffle(order)
    wanted = round(BLOCKED_DOOR_SHARE[hazards] * len(door_list))
    for i in order:
        if wanted <= 0:
            break
        trial = list(door_list)
        trial[i] = Door(**{**asdict(trial[i]), "blocked": True})
        if connected(len(room_list), trial):
            door_list = trial
            wanted -= 1
    target_list = []
    for i, p in targets:
        if p.on is not None:
            cover = "hidden"
        elif any(gw.distance_to_rect(p.x, p.y, q.rect) < NEAR_FURNITURE_M for q in furniture[i]):
            cover = "near"
        else:
            cover = "open"
        target_list.append(Target(i, p.x, p.y, cover))
    return TestMap(seed, room_list, door_list, target_list, [(s.x, s.y, s.room) for s in spawns],
                   settings.width, settings.depth, hazards)


def build_set(seeds, hazards: str = "some", difficulty: str = "medium") -> list:
    """Test maps for several seeds (target difficulty as in generate_world: easy, medium, hard)."""
    settings = gw.Settings(detail="basic", target_difficulty=difficulty)
    return [build(seed, hazards, settings) for seed in seeds]
