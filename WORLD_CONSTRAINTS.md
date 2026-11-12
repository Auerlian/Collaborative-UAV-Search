# World constraints

The rules `generate_world.py` follows when it builds a world, written for generator version 0.12.
The numbers are defaults. Those with a flag can be changed from the command line; the rest are constants
at the top of `generate_world.py`. Furniture rules are in `furniture_catalogue.py`.

## Building and walls

- The building is 20 × 15 m (`--width`, `--depth`) and centred on the origin.
- Walls are 2.5 m high and 0.1 m thick. Outer walls extend slightly so the corners close.
- The floor stops at the outside face of the outer walls.
- A ceiling covers the whole building at the top of the walls (2.5 m). It has collision, and its underside is a
  plane facing down, so cameras and lidar inside the building see it but the Gazebo window, looking from above, sees
  straight through. It casts no shadow, so the rooms stay lit.

## Room layout (BSP)

- **Room size:** any side longer than 9 m (`--max-room`) is always split if it can be. No room side goes
  below 3 m (`--min-room`), except corridors. The maximum must be at least twice the minimum.
- **Variety:** an area already under the maximum is still split 50% of the time (`--split-chance`), if it is
  big enough.
- **Split direction:** across the long side if one side is more than 1.25× the other, otherwise random.
- **Wall positions:** snapped to a 0.5 m grid (`--grid`).

## Corridors

- A split becomes a corridor 50% of the time (`--corridor-chance`) when there is space.
- Corridors are 2 m wide and at least 6 m long, and leave a normal-sized room on each side.
- A corridor runs the full length of the cut and is never split further.

## Room types

### Constrained types, settled first

- **Corridor:** any strip carved out as above. If it cannot get two neighbours that can take doors, it becomes
  an ordinary room.
- **Cupboard:** any room of 10.5 m² or less (`--cupboard-area`).
- A cupboard becomes an ordinary room if any of these apply:
  - it is the only link between parts of the building
  - it only borders other cupboards
  - a corridor needs it as a neighbour to reach two rooms that can take doors

### How many of each ordinary type

| Type | Limit |
| --- | --- |
| Kitchen | Exactly 1 |
| Living room | At least 1, with a 30% chance of a second if at least 3 rooms are still unassigned |
| Dining room | At most 1, included 75% of the time |
| Bedroom | At least 1 |
| Bathroom | At least 1, about 1 per 2.5 bedrooms |

Maps with fewer than four ordinary rooms fill them in this order: living room, kitchen, bedroom, bathroom.

### Picking rooms by size

This is weighted randomness, not a strict order.

- Rooms are ranked from smallest (0) to largest (1). The preferred ranks are living room 1.0, kitchen and
  dining room 0.6, and bathroom 0.
- Bedrooms take whatever is left.
- A room next to the kitchen is 3× as likely to become the dining room.
- A bathroom only goes where a single door still keeps the whole building connected. If it fits nowhere, the
  room becomes a bedroom.

## Doors

- **Size:** 1.0 m wide and 2.1 m high, with wall above.
- **Position:** two rooms need at least 1.6 m of shared wall to have a door. The door sits at a random point,
  at least 0.3 m from each end of that wall.
- **Main routes:** a minimum spanning tree with random weights joins all rooms except cupboards and bathrooms.
  Walls into bedrooms cost more, so bedrooms are joined last.
- **Cupboards and bathrooms:** exactly one door, to a neighbour that is not a cupboard or bathroom.
- **Corridors:** at least two doors, avoiding bedrooms where possible.
- **Kitchen and dining room:** always get a door between them if they share a wall.
- **Extra doors:** each remaining wall has a 20% chance of a door (`--extra-door-chance`), but never into a
  bedroom, cupboard or bathroom.
- **Reachability:** every room must be reachable through doors. The generator stops with an error if not.
  This check ignores furniture (see [Not enforced yet](#not-enforced-yet)).

## Furniture

Models come from Gazebo Fuel (OpenRobotics) and are pinned to specific versions. Most are CC-BY 4.0 and need
crediting; Table, Cabinet and Bookshelf are CC0. `--no-furniture` leaves them out.

### Placement

- **Against a wall:** back to the wall, 2 cm off it.
- **Centre:** at least 0.8 m from every wall.
- **In front of:** faces its parent from 0.3 m away. If the parent has no back, any side can be used.
- **Spacing:** pieces stay at least 0.1 m apart and fully inside the room.
- **Doorways:** an area 1.2 m wide and 1 m deep, on both sides of each door, stays clear.
- **Attempts:** each piece gets 30 tries, then its alternative (if it has one) gets 30 tries.

### What each room gets

| Room | Required | Optional (chance) |
| --- | --- | --- |
| Bedroom | Double bed, or single if it won't fit | Bedside tables 1–2 (90%), drawer (60%) |
| Bathroom | Toilet | Bathtub (80%) |
| Kitchen | Oven, fridge | Countertop (90%), sink (90%) |
| Dining room | Table in the centre | Chairs 2–6 facing the table (always tried), cabinet (50%) |
| Living room | Sofa | Coffee table in front of the sofa (80%), armchairs 1–2 (70%), TV stand (60%), bookshelf (50%) |
| Cupboard | 1–3 shelves (at least 1 must fit) | Bookshelf (50%) |
| Corridor | None, kept clear for flying | None |

Chairs are not required, so a dining room can end up with fewer than two if they do not fit. This is rare: 3 of
764 dining rooms across 1,000 seeds had a single chair, and none had zero.

### When required furniture won't fit

- The room tries bedroom, living room, dining room, bathroom and cupboard, in that order, skipping any that would
  break the door rules or the kitchen and dining room limits.
- If that removes the only kitchen, living room, bathroom or bedroom, another room takes that type if it can.
- If nothing fits, the room stays empty and the terminal prints a note.

## Search target

- Targets are never in the drones' start room. The start room is chosen first, then the targets.
- All other rooms, of any type, are visited in a random order. The first 3 (`--min-targets`) with free floor each get a
  target. Every room after that has a 10% chance (`--extra-target-chance`) of getting one too.
- So a world has at least 3 targets, and bigger maps tend to have more. With default settings, 37% of worlds have 3,
  38% have 4, 18% have 5, and the rest 6 to 9.
- A room only gets a second target if there are too few rooms otherwise, as in very small maps.
- If there is not enough free floor outside the start room for the minimum, the generator stops with an error. Maps
  of only one or two rooms always fail this.
- The target is a 0.43 m figure, `models/target/meccha_chameleon.glb`, standing on the floor at a random angle.
- It goes on free floor: inside the room, at least 0.1 m from furniture and other targets, and out of the doorway
  areas.
- Its collision is a box around the figure. The world file points to the mesh by its full path on the machine that
  generated it.

## Drone start positions

- Three start positions, all in one room, are stored in the SDF as frames (`drone_spawn_0` to `drone_spawn_2`)
  at 0.06 m height. `start.py` reads them, and worlds without them use its old default positions.
- The room is a living room, dining room, kitchen or bedroom, with more open floor making it more likely.
  Corridors are only a fallback. Cupboards and bathrooms are never used.
- Each drone starts at least 0.8 m from walls and furniture, at least 0.4 m outside door areas, and at least
  1.5 m from other drones.
- Each drone faces the best of 8 directions and must have at least 2 m of clear flight that way, allowing for
  the drone's 0.4 m radius.
- If no room qualifies, the generator stops with an error.

## Reproducibility

- The same seed and settings give an identical file.
- Layout, types, doors, furniture, start positions and targets each use their own random stream from the seed.
  Changing the target settings moves no walls, doors, furniture or drone start positions.
- The generator version, seed and settings are written at the top of each SDF.

## Not enforced yet

Figures are from 1,000 seeds with default settings, at generator version 0.8. Targets, added in 0.9, are
not counted as furniture in these figures.

- **Furniture can cut off rooms.** Doorways stay clear, but furniture can still block the way between a doorway
  and the rest of a room. Maps with an unreachable room: 13% when flying at 1 m (furniture taller than 0.9 m
  blocks), 39% if all furniture blocks.
- **Bedrooms can be walkways.** The bedroom door rule is only a preference, and about 23% of bedrooms have doors
  to two or more rooms other than cupboards and bathrooms (measured at version 0.5).
- **Some seeds have no start position.** Seeds 824 and 948 stop with an error. Small maps fail more often: 19%
  at 9 × 7 m and about 50% at 6 × 6 m.
- **Doorway clearance is unconfirmed.** The drone is about 0.64 m across its rotors, leaving about 18 cm each side
  in a 1 m door when flying straight through.
- **Not built yet:** difficulty settings.
