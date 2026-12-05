# Map heights and passage waits

How the planner's 2D map (`exploration.py`) treats furniture, lamps and doorways by height, and how drones wait for
each other at passages (`explore_runner.py`). Simulator truth was used only to measure, never by the drones.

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

## Passage waits

- **Pull aside once per wait.** A blocked drone moves to a nearby low-risk spot once, then holds, and gives up the
  task after 8 s (30 s if the teammate is moving). Before, the time limit was checked after pulling aside, so a drone
  that found a spot every check pulled aside again and again (seed 111: 12 times in 45 s on one task).
- **Timing, not just place.** A drone waits for a teammate only where their routes come within 1.2 m at about the same
  time (this drone at 0.3-1.0 m/s, the teammate within 40% of its measured speed, 1 s apart). In seed 111 runs 65% of
  the waiting was for a teammate that was flying, and 70% of it in open rooms. A teammate that is hovering, in a
  passage, out of date (no position for 1 s) or stopping on the route still holds the drone, as before.
- Narrow passages are still flown one drone at a time, and `drone_flight` still keeps drones 1 m apart.
