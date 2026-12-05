# Map heights and passage waits

How the planner's 2D map (`exploration.py`) treats furniture, lamps and doorways by height, what the cameras have
searched at more than one height, and how drones wait for each other at passages (`explore_runner.py`). Simulator truth was used only to measure, never by the drones.

## Heights

Each OctoMap column is classed from the cells in the flight band, measured from the local floor under it (the SLAM
map's own height drifts 0.2-0.5 m from place to place):

| Class | Rule | Effect |
| --- | --- | --- |
| tall | the stack standing on the floor reaches 1.4 m (walls, wardrobes) | obstacle; counts as wall for doorways |
| furniture | the stack ends below 1.4 m | obstacle; "furniture below" risk zone |
| low | the stack ends at 0.6 m or lower (beds, sofas) | may be flown over (below) |
| hanging | nothing below 1.45 m (lamps, door tops, shelves) | obstacle only where it reaches the drones' height |

- **Doorways only in walls.** A crossing (flown 0.3 m from obstacles, against 0.45 m elsewhere) is laid only where the
  obstacles either side are wall. In saved runs only 99 of 422 crossings were real doors; 147 had furniture beside
  them. Real doors keep their crossing (100 of 107 in replays).
- **Lamps are risk zones, not walls.** A cell from 1.6 m above the floor is above the drones (their top is at most
  1.45 m above the floor 99% of the time at the 1.15 m search height). Lamps there no longer block, but only where a
  lidar ray has crossed the space under them empty at 0.70-0.85 m: a third of the lamps hang over a table or bed whose
  top the lidar often misses.
- **Door tops never close a door** (a hanging strip between two wall jambs).
- **Flying over low furniture.** A low column is flown over at 1.3 m only if rays crossed it empty at 0.70-0.85 m
  (proving its top is lower) and nothing hangs within 1.4 m. The drone climbs in place before such a leg; legs are
  split where they enter and leave the furniture. In these worlds most furniture is 0.8-0.9 m tall, so this is rare.

## The clean map and the furniture map

Mission Control's explored map used to draw every obstacle cell as wall. Now (drawing only: routes still avoid every
obstacle cell):

- **Walls** are tall columns and anything within 0.3 m of one (door jambs, a wall whose top the lidar missed), without
  fragments under 6 cells.
- **Ghost walls are left out.** Each cell keeps lidar evidence: +2 for every scan with a ray ending there, -1 for every
  scan with a ray passing through it at the drones' own height (1.0-1.4 m). A wall cell at -6 or below is a ghost,
  a wall recorded while SLAM's pose was off: on seed 111 (5 Dec) most of the bars across rooms were such walls, with
  no wall or object there in truth. `ghost_wall_m2` in the map stats counts them. They still block routes: clearing a
  real wall by mistake would be far worse than a messy picture.
- **Furniture is a list of objects**, not wall: connected furniture cells away from walls, joined across one-cell
  gaps, at least 0.1 m^2, each with a kind (table: mostly raised; low furniture; furniture; lamp), its top and
  underside, an outline and a label ("Table 0.8 m"), and how much of its top and legroom is still unseen. Specks
  smaller than that are not drawn.

## Searching at more than one height

Searched used to mean open floor only. Floor covered by furniture never counted, so targets on a bed or under a
table were never looked for. The map now keeps two more layers, from the same OctoMap columns:

| Layer | What it is | Seen when |
| --- | --- | --- |
| floor | open floor, as before | in the camera's floor footprint, 2D line of sight |
| furniture tops | a furniture column's top, m above the local floor | the camera looks down at it at 16-41.5 degrees (its floor view at 1.15 m) and the sight line passes over everything on the way |
| under tables | floor under furniture whose lowest cell is at least 0.5 m up (tables, not beds, whose sides map from 0.2-0.4 m) | the same angles, with the sight line passing under the table top |

- The line of sight is tested in height along the line: walls and obstacles of unknown height block it, furniture
  blocks only where the line passes between its underside and its top (0.1 m margins for the 0.2 m OctoMap cells).
  The camera height is the drone's own height, so a drone flown higher sees a top from farther away.
- Search viewpoints count unsearched tops and floor under tables as well as floor, so once the floor is done the
  drones still look at the furniture. A flown viewpoint marks what it was chosen for, so it is not handed out again.
- **Each piece of furniture is a task** of its own once 0.3 m^2 of its top or legroom is unseen (the 4 largest per
  decision): "Search top of low furniture 0.6 m", "Look under table 0.8 m", from the view that shows most of it.
- **The floor test knows heights too.** A sight line to the floor is blocked by an obstacle only where it passes
  through the obstacle's height span: over a low bed or under a table's top it passes, so the floor beyond counts as
  seen (from 2.8 m the floor past a 0.8 m table is seen under it; from 2.2 m the top hides it).
- Mission Control's explored map shows furniture seen (light green) and not yet seen (light blue), and the mission's
  end line gives the m^2 of each layer.
- Not done: flight height still does not change for search (1.15 m, 1.3 m only over low furniture), so nothing lower
  is tried: under a coffee table (0.34 m) or a bookshelf's boards (seen only from the front) are not covered. Tops
  above about 1.05 m cannot be seen from 1.15 m. The floor inside a bath (below its rim) is still blocked by the rim
  in the 2D floor test. In view is not the same as detected: coverage is still an estimate. Fan's planner
  (`mission_planner_handoff/`) was not reused: it reads occupancy from the generated world. Not yet flown live.

## Passage waits

- **Pull aside once per wait.** A blocked drone moves to a nearby low-risk spot once, then holds, and gives up the
  task after 8 s (30 s if the teammate is moving). Before, the time limit was checked after pulling aside, so a drone
  that found a spot every check pulled aside again and again (seed 111: 12 times in 45 s on one task).
- **Timing, not just place.** A drone waits for a teammate only where their routes come within 1.2 m at about the same
  time (this drone at 0.3-1.0 m/s, the teammate within 40% of its measured speed, 1 s apart). In seed 111 runs 65% of
  the waiting was for a teammate that was flying, and 70% of it in open rooms. A teammate that is hovering, in a
  passage, out of date (no position for 1 s) or stopping on the route still holds the drone, as before.
- **Verify and crash checks have right of way.** They end the mission or answer a crash, so a teammate searching or
  exploring gives way: its planned route no longer holds the verifier back (only where it actually is), and if it is
  hovering in the way it moves aside. A verifier does not pull aside for lower-priority work and is never dropped
  for traffic; after 60 s still blocked it tries another view of the same target. A teammates' run (5 Dec) had a
  verify dropped three times in 30 s, each time "Drone 3 is in the way", and no target confirmed in 4 minutes.
- **A passage is held only ahead.** A drone's reservation of a passage covers only the part of its route still
  ahead of it; the part it has flown is free. Before, it held the whole passage until it left, and a drone well
  past a doorway still stopped a teammate behind it.
- Narrow passages are still flown one drone at a time, and `drone_flight` still keeps drones 1 m apart.
