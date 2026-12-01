# World constraints

The rules `generate_world.py` follows when it builds a world, written for generator version 0.16.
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

## Detail level

`--detail` sets how dressed the rooms are. Everything else, including the start positions and targets, is the same
at every level.

| Level | What the rooms get | Items per world |
| --- | --- | --- |
| `basic` | Furniture only, exactly as generator 0.12 made it | about 35 |
| `decorated` | Furniture, plus paint, floor colours, rugs, mats and posters | about 35 |
| `full` (default) | All of that, plus props | about 80 |

The Fuel furniture is the 19 models listed first in `furniture_catalogue.py` (`FURNITURE`); everything else in the
catalogue is a prop.

## Furniture and props

Props are only placed at the `full` detail level. Furniture and some props come from Gazebo Fuel and are pinned to
specific versions. Other props are Poly Haven models stored in `models/props/`. Sources and licences are in `models/props/CREDITS.md`. `--no-furniture` leaves
all of them out.

### Placement

- **Against a wall:** on the floor, back to the wall, 2 cm off it.
- **Centre:** on the floor, at least 0.8 m from every wall.
- **In front of:** on the floor, facing its parent from 0.3 m away. If the parent has no back, any side can be used.
- **On:** standing on the top surface of its parent, such as a TV on its stand or a kettle on the counter. It may
  stick out up to 4 cm past the edge. If both have a back, it faces the same way as its parent.
- **Wall-hung:** flat on a wall, with its middle at a random height: 1.4–1.65 m for pictures and mirrors, 1.75–1.95 m
  for clocks.
- **Ceiling:** hanging from the ceiling within 0.3 m of the middle of the room.
- **Spacing:** pieces stay at least 0.1 m apart where they are at the same height, and fully inside the room. A piece
  on top of another is allowed to touch it.
- **Doorways:** an area 1.2 m wide and 1 m deep, on both sides of each door, stays clear of everything except items
  standing on other furniture and ceiling lights. This also keeps pictures from hanging beside a door.
- **Attempts:** each piece gets 30 tries, then its alternative (if it has one) gets 30 tries.

### What each room gets

| Room | Required | Optional (chance) |
| --- | --- | --- |
| Bedroom | Double bed, or single if it won't fit | Bedside tables 1–2 (90%), drawer (60%), alarm clock on a bedside table (50%), small plant on a bedside table (30%), teddy on the drawer (30%), floor lamp (30%), guitar (30%), backpack (40%), basket (30%), large plant (30%), mirror (40%), ceiling light (90%) |
| Bathroom | Toilet | Bathtub (80%), cleaning bottle (40%), basket (30%), mirror (70%), ceiling light (80%) |
| Kitchen | Oven, fridge | Countertop (90%), sink (90%), kettle (70%), toaster (50%) and fruit bowl (50%) on the countertop, bin (70%), wall clock (40%), ceiling light (90%) |
| Dining room | Table in the centre | Chairs 2–6 facing the table (always tried), cabinet (50%), 2–4 plates (70%) and a vase (50%) on the table, small plant on the cabinet (40%), large plant (40%), wide picture (60%), chandelier or ceiling light (90%) |
| Living room | Sofa | Coffee table in front of the sofa (80%), armchairs 1–2 (70%), TV stand (60%), bookshelf (50%), TV on the stand (90%), vase on the coffee table (40%), small plant on the bookshelf (40%), large plant (60%), floor lamp (50%), side table (40%), picture (50%), wide picture (50%), wall clock (30%), ceiling light (90%) |
| Cupboard | 1–3 shelves (at least 1 must fit) | Bookshelf (50%), 1–2 cardboard boxes (70%), cleaning bottle (50%) |
| Corridor | None | Picture (50%), wide picture (40%), mirror (30%), wall clock (30%), ceiling light (90%). The floor stays clear for flying |

Chairs are not required, so a dining room can end up with fewer than two if they do not fit. This is rare: 3 of
764 dining rooms across 1,000 seeds had a single chair, and none had zero.

With default settings a world has about 80 furniture items and props.

### When required furniture won't fit

- The room tries bedroom, living room, dining room, bathroom and cupboard, in that order, skipping any that would
  break the door rules or the kitchen and dining room limits.
- If that removes the only kitchen, living room, bathroom or bedroom, another room takes that type if it can.
- If nothing fits, the room stays empty and the terminal prints a note.

## Decoration

Decoration is only added at the `decorated` and `full` detail levels. It is made of coloured boxes with no collision, so it blocks nothing and is ignored by every placement
rule except where noted.

- **Paint:** each room's walls get one colour from a palette for its room type, on the inside faces only, with the
  doorways left open. No wall is light grey, as that is the target's colour.
- **Floors:** each room gets a floor colour: wood tones for bedrooms, living rooms, dining rooms and corridors (or
  carpet in some bedrooms), tiles for kitchens and bathrooms, and plain grey for cupboards.
- **Rugs:** two-tone rugs near the middle of bedrooms (70%), living rooms (80%) and dining rooms (50%). They can go
  under furniture.
- **Runners:** a 0.7 m wide runner along 40–70% of a corridor (60%).
- **Mats:** in bathrooms (70%) and kitchens (40%), on floor not covered by furniture.
- **Posters:** 1–3 abstract posters in each bedroom (80% each), made of a frame, a background and a few coloured
  blocks. They hang like pictures and keep clear of furniture, other wall items and doorways.
- `--colour-rooms` replaces the floor colours with one tint per room type, for checking types by eye. Nothing else
  changes.

## Search target

- Targets are never in the drones' start room. The start room is chosen first, then the targets.
- All other rooms, of any type, are visited in a random order. The first 3 (`--min-targets`) with free floor each get a
  target. Every room after that has a 10% chance (`--extra-target-chance`) of getting one too.
- So a world has at least 3 targets, and bigger maps tend to have more. With default settings, 37% of worlds have 3,
  38% have 4, 18% have 5, and the rest 6 to 9.
- A room only gets a second target if there are too few rooms otherwise, as in very small maps, or if it holds a
  group (below).
- **Groups** (`--group-chance`, default 0, so off): with this chance, the first room in the visiting order of at least
  9 m² gets 2 to 4 targets, fewer if they don't fit. They count towards the minimum, and that room gets no more.
  Groups let a camera see several targets at once; `capture_dataset.py targets` turns them on for some worlds.
  At 0 the generator makes no extra random draw, so worlds are the same as before.
- If there is not enough free floor outside the start room for the minimum, the generator stops with an error. Maps
  of only one or two rooms always fail this.
- The target is a 0.43 m figure, `models/target/meccha_chameleon.glb`. Targets in the same room stay at least 0.1 m
  apart.

### Target difficulty

`--target-difficulty` sets how hidden the targets are. Everything else in the world is the same at every level.

| Level | Where targets go | Default seeds 0–399 |
| --- | --- | --- |
| `easy` (default) | Anywhere on free floor, upright at a random angle: inside the room, at least 0.1 m from furniture, and out of the doorway areas. Exactly as before difficulty levels existed | median 0.58 m from the nearest furniture; 26% within 0.3 m |
| `medium` | Free floor with the same rules, but 40 possible spots are compared and ones close to furniture are much more likely (a spot 0.25 m further away is 2.7 times less likely) | median 0.25 m; 60% within 0.3 m |
| `hard` | Hidden in or under furniture where the room has somewhere to hide, otherwise as `medium`. Rooms with a hiding place are visited first | 94% hidden, with the hand-placed spots in `hiding_spots.json` (89% with the measured spots alone) |

Hiding places for `hard`, measured from each model's mesh:

| Furniture | How the target hides | Seen from |
| --- | --- | --- |
| Double or single bed | Upright inside the bed, with only its top 6–14 cm poking out of the mattress | Above the bed |
| Bathtub | Standing in the bath, its head just below the rim | Above the rim |
| Dining table | Standing under the table, among the chair legs | Under the table top |
| Coffee table | Lying on its side under the table | Under the table top |
| Bookshelf | Lying on its side on one of the three shelves | In front of the shelf |

A hidden target is placed inside its furniture, so it ignores the usual spacing from that one piece.
- Its collision is a box around the figure. The world file points to the mesh by its full path on the machine that
  generated it.

#### Hiding spots placed by hand

`hiding_spots.json` adds hiding spots placed by hand with `hiding_spot_editor.py`, for any furniture model. Hard
mode picks a piece of furniture that has spots, then one of its spots at random. Measured and placed spots are
equally likely. Without the file, or with no spots in it, hard mode is exactly as above.

- **Pose:** each spot is the target's exact pose (position, and roll, pitch and yaw) in the furniture's own frame,
  so it follows the furniture wherever it stands and however it is turned.
- **Jitter:** each time a spot is used, the target moves by up to `jitter_xy` along x and y, `jitter_z` up or down,
  and `jitter_yaw_deg` about the vertical. The editor's defaults are 2 cm and 10°.
- **View:** says where the dataset planner may expect to see the target from. `open` leaves it to the rendered
  images, `above` only from above the furniture's top, and `front` only from its front (`open` if the model has no
  front). Labels always come from the rendered images.
- **Replace measured spots:** `replace_measured: true` switches off that model's measured spots above.
- **Seeds:** a world's targets depend on the file, so the same seed gives a different hard world when its spots
  change. The other difficulty levels never read it.
- **Placement tag:** targets at a placed spot are recorded as `placed` in the dataset metadata.

To place spots, run the editor from a terminal on the VM's desktop (it needs Gazebo's window):

```bash
python3 hiding_spot_editor.py --list
python3 hiding_spot_editor.py Sofa
```

1. Gazebo opens, paused, with the furniture at the origin, a target at each spot it already has, and three spare
   targets in a row in front of it.
2. Select a target and move it with Gazebo's **Translate** (T) and **Rotate** (R) tools, or type its pose in the
   Component Inspector. Orbit the view to check it from a drone's height, 0.8 to 2 m up.
3. In the editor's window, **Read positions** shows each target's pose in the furniture's frame and ticks the ones
   that have moved. Set each one's view rule, jitter and an optional note.
4. **Save** writes every ticked target as that model's spots, replacing its earlier list. Untick a target to delete
   its spot. **Add target** puts another spare target in front of the furniture.

The model name can be any unique part of the name `--list` shows (`sofa`, `bookshelf`). The furniture must stay
upright; if it is moved or turned about the vertical, spots are still saved relative to it.

## Drone start positions

- Three start positions, all in one room, are stored in the SDF as frames (`drone_spawn_0` to `drone_spawn_2`)
  at 0.06 m height. `start.py` reads them, and worlds without them use its old default positions.
- The room is a living room, dining room, kitchen or bedroom, with more open floor making it more likely.
  Corridors are only a fallback. Cupboards and bathrooms are never used.
- Each drone starts at least 0.8 m from walls and furniture, at least 0.4 m outside door areas, and at least
  1.5 m from other drones.
- Each drone faces the best of 8 directions and must have at least 2 m of clear flight that way, allowing for
  the drone's 0.4 m radius.
- Anything whose bottom is more than 1.5 m up, such as a ceiling light, does not count as in the way.
- If no room qualifies, the generator stops with an error.

## Reproducibility

- The same seed and settings give an identical file.
- Layout, types, doors, furniture, start positions, targets and decoration each use their own random stream from
  the seed.
  Changing the target settings moves no walls, doors, furniture or drone start positions.
- The generator version, seed and settings are written at the top of each SDF.
- `--trace FILE` also writes every step to a JSON file for animating, and leaves the SDF unchanged
  (see `GENERATION_TRACE.md`).

## Not enforced yet

Unless a point says otherwise, figures are from 1,000 seeds with default settings, at generator version 0.8.
Targets, added in 0.9, are not counted as furniture in these figures.

- **Furniture can cut off rooms.** Doorways stay clear, but furniture can still block the way between a doorway
  and the rest of a room. At version 0.16, for the x500 (about 0.8 m across its rotor tips) starting from its spawn,
  maps with an unreachable room: 15% when flying at 1 m (furniture taller than 0.9 m and not hanging above 1 m
  blocks), 85% if all furniture blocks. Walls and doorways alone cut off no room, so all of these are furniture. If
  the drone is treated as a point, no map has an unreachable room at 1 m. (At version 0.8, measured differently: 13%
  and 39%.)
- **Bedrooms can be walkways.** The bedroom door rule is only a preference, and about 23% of bedrooms have doors
  to two or more rooms other than cupboards and bathrooms (measured at version 0.5).
- **Small maps often fail.** At version 0.16, none of 1,000 seeds fail with default settings (at 0.8, seeds 824 and
  948 had no room for the drones). At 9 × 7 m, 69% of seeds stop with an error: 22% because no room fits the three
  drones, and 48% because there is not enough free floor for the targets outside the drones' start room. At 6 × 6 m,
  99% fail (300 seeds each). A failed seed writes no world, and the dataset tools skip it.
- **Doorway clearance is unconfirmed.** The x500 is about 0.78 m across its rotor tips (they reach 0.39 m from its
  centre), leaving about 11 cm each side in a 1 m door when flying straight through.
