# Sightings while moving

How the mission turns detector boxes into targets (`target_map.py`), including boxes seen in transit. Simulator truth
was used only to measure, never by the drones.

Boxes already counted during every task (explore, transit, search, verify). Moving made them less reliable in two
ways, which caused false confirmations.

## What was wrong

- **The drone was taken as level.** A box is placed on the floor along the ray through its bottom edge. Flying, the
  drones pitch over 2.8 degrees 10% of the time and over 8.9 degrees 1% of the time (Gazebo truth, seed 111, 5 Dec).
  At 5 m range, 5 degrees of tilt puts a target anywhere from 3.5 to 8.2 m away.
- **The image's pose could be 1 s old.** The pose nearest the image's time was used if within 1 s: up to 1.5 m or
  20 degrees off in transit.
- **Far sightings could confirm.** Two pilot runs on seed 127 (4 Dec) each confirmed a second target 3 m from a real
  one already found: far sightings of the same figure, placed wrong. One on seed 108 was confirmed near a wall mirror
  (not explained).

## What changed

- **Tilt.** Boxes are placed using the drone's roll and pitch as well as its yaw (the navigation pose, not truth).
- **Timing.** An image gets the pose interpolated at its own time from poses at most 0.2 s either side, else the
  nearest pose within 1 s (with 0.2 s alone, 14 of 30 boxes in one live run had no pose).
- **One verify look confirms.** As a person checks: a target seen from anywhere (in transit, searching, from afar)
  is only a candidate; a drone then flies to where the target was seen most clearly from within 3.5 m (else a
  point 1.2-3.2 m from it), faces it, and looks once. From a ring point 1.8 m out a figure in a bath was all behind
  the rim. The look lasts until 3 detector frames from that point are back (at most 20 s: the detector manages
  about 3 frames/s for the whole fleet), counted by each image's own time; a frame taken up to 2.5 s after the look
  while the drone is still within 0.8 m of the point counts too. Only sightings of the candidate looked at count.
  Two frames within 4 m with a mean confidence of 0.75, or one at 0.85, confirm it; the verdict is given 5 s after
  the look, for frames still in the detector. If the look does not see it, it is not counted; seen again later, it
  gets one more look. On 5 Dec real targets scored 0.87-0.95 at verify points and lookalikes 0.35-0.71; at a 0.6
  mean, and with a look's frames credited to every target in view, a lookalike was confirmed (seed 131 hard, run
  e224b7). Before, it took 3 sightings within 4 m from 2 viewpoints and up to two verify visits, so a verify that
  was interrupted held a target up for minutes. A sighting's error grows with the square of its range (1 degree:
  +-0.5 m at 4 m, +-1.6 m at 7 m), so a target's position is weighted by 1/range^4: the close look decides it.
- **Verify has right of way** (`documentation/MAP_HEIGHTS_AND_PASSAGES.md`, passage waits): it is never dropped for
  traffic.
- **Every box has a recorded decision.** Accepted, or why not: no pose at the image time, not flying, above the
  horizon, wrong size for its range, too far, view blocked on the map, off the mapped floor. Counts are in the
  mission summary (`targets.sightings`); the latest 300 decisions, with the drone's task and speed, range, tilt and
  confidence, are in `mission.json` (`sighting_trace`).

## Targets on furniture

Every box used to be placed where its bottom edge's ray meets the floor. A figure poking out of a bed was therefore
placed on the floor beyond the bed (in the test: 7.0 m from the camera instead of 3.2 m, 3.7 m past the figure),
judged the wrong size or too far, and had it got through, rejected as not near open floor. Now it is placed within
0.06 m. The hard worlds put most targets in furniture (generate_world
`--target-difficulty hard`: on mattresses, in baths, under tables, on shelves); every pilot world was easy.

- The ray is followed down through the drones' map: a box whose ray meets a furniture top from above is a target
  standing on that top, placed where the ray crosses the top's height. A raised top (a table) lets the ray pass
  under it to the floor.
- On furniture a figure may show as little as 12% of its height (6-14 cm poking out of a mattress); on the floor
  still half or more.
- Line of sight is tested by height against the OctoMap's columns: it passes over a bed, not through a wall.
- A ray that meets a solid obstacle's face low down (at most 1.0 m: a bookshelf's boards are at 0.06-0.81 m) is a
  target in it, placed at the face; higher up a wall (posters, mirrors) it is not a target. Before, a target in a
  shelf was placed behind it and rejected as "view blocked".
- Points on a mapped furniture top are accepted as well as points near open floor. A confirmed target's `base_m`
  says which (0 on the floor).

## Not done

- Flown live on 5 Dec (seed 131 hard): real targets confirmed by one look, including one in a bath from its best
  view; lookalikes and duplicates written off. The 0.75/0.85 bar rests on 16 real and 7 lookalike verify frames:
  the fleet-size runs (`experiments/README.md`) will measure real and false confirmation rates properly.
- The camera faces the way of travel only with `face_travel` (`HEADING_WHILE_MOVING.md`, on in the mission).
- The mirror false confirmation is not explained; the size check passed it. Allowing small boxes on furniture
  could let more lookalikes through there.
- Mission Control's own live-feed target overlay still places boxes on the floor (it has no furniture map).
