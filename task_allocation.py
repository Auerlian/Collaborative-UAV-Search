"""
Fleet task allocation for the exploration mission: one score for every task, and the best assignment of the whole
fleet to tasks, decided together.

The problem. Every decision (explore_runner.DECIDE_EVERY_S, and whenever a drone finishes a task) there are n drones
free to take ordinary work and m candidate tasks: explore an unexplored region (its frontier) or search a patch of
seen-but-unsearched floor. Each drone does one task at a time and each task needs one drone. In Gerkey and Mataric's
taxonomy of multi-robot task allocation this is ST-SR-IA (single-task robots, single-robot tasks, instantaneous
assignment), which is exactly the optimal assignment problem: choose drone-task pairs, no drone or task used twice,
that maximise the total utility. The Hungarian method (Kuhn 1955; Munkres 1957) solves it exactly in O(n^3);
scipy.optimize.linear_sum_assignment implements it (with rectangular matrices: more tasks than drones is fine).

The utility. Every task is scored in one currency, so exploring and searching compete fairly: the floor it is
expected to make known (m^2) per second of the drone's time, as in utility-minus-cost and market-based multi-robot
exploration (Simmons et al. 2000; Burgard et al. 2005; Dias et al. 2006):

    utility = value_m2 * role * room * owner * conflict * blocked / (travel_m / TRAVEL_MPS + overhead_s)

  value_m2   explore: the unknown floor behind the frontier (exploration.frontier_regions); search: the floor the
             patch's viewpoint shows (exploration.search_patches)
  role       the drone's role prefers its kind of work (ROLE_BONUS), never forbids the other
  room       a room that is nearly searched (ROOM_DONE) is worth little more searching (ROOM_DONE_FACTOR)
  owner      a task in a room another drone is working in counts less (OWNED_FACTOR): one drone per room
  conflict   a route that passes close to a teammate (its position or where it is flying) counts less
             (CONFLICT_FACTOR): fewer crossings, fewer doorway waits
  blocked    a route through a single-file stretch (doorway, corridor) a teammate is in now counts much less
             (BLOCKED_FACTOR): the passage is reserved, so the drone would only queue behind it. This is the
             reservation idea of cooperative path planning (Silver 2005) applied when choosing tasks
  overhead_s turning, hovering and the stop at every waypoint

Burgard et al. reduce a frontier's utility near targets already given to other robots; the owner and conflict
factors do the same for rooms and routes.

Hysteresis: a drone already flying an ordinary task keeps it unless the new assignment is clearly better
(KEEP_BONUS), so it does not turn back and forth between decisions.

References
  B. P. Gerkey, M. J. Mataric. A formal analysis and taxonomy of task allocation in multi-robot systems. IJRR, 2004.
  H. W. Kuhn. The Hungarian method for the assignment problem. Naval Research Logistics Quarterly, 1955.
  J. Munkres. Algorithms for the assignment and transportation problems. J. SIAM, 1957.
  B. Yamauchi. A frontier-based approach for autonomous exploration. CIRA, 1997.
  R. Simmons et al. Coordination for multi-robot exploration and mapping. AAAI, 2000.
  W. Burgard, M. Moors, C. Stachniss, F. Schneider. Coordinated multi-robot exploration. IEEE T-RO, 2005.
  M. B. Dias, R. Zlot, N. Kalra, A. Stentz. Market-based multirobot coordination: a survey. Proc. IEEE, 2006.
  D. Silver. Cooperative pathfinding. AIIDE, 2005.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import linear_sum_assignment

TRAVEL_MPS = 1.0            # average speed with the stops at every waypoint (drone_flight's speed law)
OVERHEAD_S = {'explore': 4.0, 'search': 7.0}   # turning and looking: search hovers DWELL_S and turns to its heading
ROLE_BONUS = 1.35           # a role's own kind of work counts this much more
ROOM_DONE = 0.85            # a room this much searched ...
ROOM_DONE_FACTOR = 0.3      # ... is worth this much of its value to search more
OWNED_FACTOR = 0.6          # a task in a room another drone is working in (and this one is not)
CONFLICT_M = 1.0            # a route passing this close to a teammate (where it is, or where it is flying) ...
CONFLICT_FACTOR = 0.6       # ... counts this much
BLOCKED_FACTOR = 0.2        # a route through a single-file stretch a teammate holds (seed 44376, 2 Dec 10:48: 161 of
                            # 913 drone-seconds spent waiting; 13 tasks dropped for a drone in the way, each time for
                            # another task through the same corridor)
KEEP_BONUS = 0.3            # a drone keeps its task unless the new one is this much better


def utility(value_m2: float, travel_m: float, kind: str, *, role: str = 'standard', room_searched: float = 0.0,
            owned: bool = False, conflict: bool = False, blocked: bool = False) -> tuple:
    """(utility in m^2 per second, the factors applied) for one drone and one task."""
    if not math.isfinite(travel_m) or value_m2 <= 0:
        return 0.0, {}
    factors = {}
    if (role == 'explorer' and kind == 'explore') or (role == 'searcher' and kind == 'search'):
        factors['role'] = ROLE_BONUS
    if kind == 'search' and room_searched >= ROOM_DONE:
        factors['room'] = ROOM_DONE_FACTOR
    if owned:
        factors['owner'] = OWNED_FACTOR
    if conflict:
        factors['conflict'] = CONFLICT_FACTOR
    if blocked:
        factors['blocked'] = BLOCKED_FACTOR
    value = value_m2 * math.prod(factors.values())
    return value / (travel_m / TRAVEL_MPS + OVERHEAD_S.get(kind, 4.0)), factors


def assign(utilities: np.ndarray) -> list:
    """
    The optimal assignment (Hungarian method): [(drone row, task column)] maximising the total utility, each drone
    and each task used at most once. Pairs with no utility (unreachable, excluded) are left out.
    """
    if utilities.size == 0:
        return []
    u = np.where(np.isfinite(utilities), utilities, 0.0)
    rows, cols = linear_sum_assignment(-u)
    return [(int(r), int(c)) for r, c in zip(rows, cols) if u[r, c] > 0.0]


def near_route(route, others, within: float = CONFLICT_M) -> bool:
    """True if any point of a route passes within `within` m of any of the other points (teammates)."""
    if not route or not others:
        return False
    a = np.asarray(route, float)
    b = np.asarray(others, float)
    d = np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])
    return bool((d < within).any())
