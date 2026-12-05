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
- **Timing.** An image gets the pose interpolated at its own time from poses at most 0.2 s either side, else none.
- **Close views confirm.** Only sightings within 4 m (the cameras' search range) count towards the 3 sightings from
  2 viewpoints. A sighting's error grows with the square of its range (1 degree: +-0.5 m at 4 m, +-1.6 m at 7 m).
  Further ones still make a candidate, which a drone verifies from 1.8-3.2 m. A target's position is weighted by
  1/range^4, so close sightings decide it.
- **Every box has a recorded decision.** Accepted, or why not: no pose at the image time, not flying, above the
  horizon, wrong size for its range, too far, view blocked on the map, off the mapped floor. Counts are in the
  mission summary (`targets.sightings`); the latest 300 decisions, with the drone's task and speed, range, tilt and
  confidence, are in `mission.json` (`sighting_trace`).

## Not done

- Not yet flown live: no measured real/false target rates or time from sighting to verification yet.
- The camera still faces where `drone_flight` holds it in transit (item 6, in Ahmad's code).
- The mirror false confirmation is not explained; the size check passed it.
