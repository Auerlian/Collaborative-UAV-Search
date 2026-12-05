# Heading while moving

The drones' cameras face forward, but in transit `drone_flight` holds the heading the drone had when the leg started
(each setpoint has yaw NaN and yaw speed 0). It turns only at a goal that asks for a heading, at 20 deg/s. So
on the way somewhere the camera often looks sideways or backwards, and sightings in transit (`SIGHTINGS_WHILE_MOVING.md`)
are luck.

## The option

`drone_flight` has a new parameter, `face_travel`, off by default in `drone_flight` (with it off nothing changes);
the mission turns it on (below). On, each transit
setpoint also carries a heading (`drone_flight/heading.py`), which PX4 follows while it flies the velocity:

- the direction of travel, smoothed (the 3D-VFH vector, turned into the world frame by the heading it was chosen in,
  so turning does not bend the path);
- turned no faster than 20 deg/s, the rate `drone_flight` already uses at goals to keep SLAM tracking;
- only when travel is more than 15 degrees off the heading, then turned until within 2 degrees, so the VFH direction
  switching between neighbouring bins does not make it hunt;
- held below 0.3 m/s (hovering, creeping through a doorway).

A goal's own heading (search and verify viewpoints) is still turned to at the goal, as before. Takeoff, landing,
holding and cancelling are unchanged. The parameter is read at the start of each leg.

The mission turns it on by default once each drone's `drone_flight` is up (the mission notes say when); turn it off
with `room_mission_node.py --no-face-travel` or `MISSION_FACE_TRAVEL=0` in its environment.

## Ownership

`drone_flight` is Abdal's. The change to it is one commit ("Add optional face-travel heading to drone_flight": a new
`heading.py`, its tests, and 15 lines in `flight_publisher.py`), so it can be handed to him with
`git format-patch -1 <commit>` or reverted on its own. It needs his agreement before it is used.

## Not done

- Flown on in every 5 Dec Gazebo run after "Face the way of travel by default" (seed 131 hard, seed 111 with 5
  drones), without a SLAM loss put down to turning. Whether it raises sightings is not measured yet. Compare with it off on the same seed: sightings in transit, verification
  time, yaw oscillation, SLAM health and collisions.
- The node's SetParameters call was not run under ROS here (no ROS on the Mac); `heading.py` is tested on its own.
