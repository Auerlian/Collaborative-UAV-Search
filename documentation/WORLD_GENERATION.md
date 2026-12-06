# World generation

`generate_world.py` builds a seeded indoor world for Gazebo. A world has rooms, corridors, doors, furniture, hidden
search targets and drone start positions. The same seed and settings always give the same world, so a seed number
is all anyone needs to fly the same map.

This page covers how to run the generator and use what it makes. The rules it follows (room sizes, room types,
door placement, furniture, target difficulty, start positions) are in
[WORLD_CONSTRAINTS.md](WORLD_CONSTRAINTS.md).

## Quick start

From the repository root:

```bash
python3 generate_world.py --seed 7 --output world.sdf
```

```bash
python3 start.py --world world.sdf
```

The first command writes the world. The second starts Gazebo, PX4 and the ROS bridge in it, with the drones at the
world's start positions. Add `--drones 3` to `start.py` for three drones.

The generator needs only Python 3, and it runs without Gazebo or ROS, including on a Mac. Gazebo downloads the
furniture from Gazebo Fuel the first time a world is loaded, so that first load needs internet access and takes
longer.

## Options

Every option has a default. Run `python3 generate_world.py --help` for the full list.

**The world**

| Option | Default | What it does |
| --- | --- | --- |
| `--seed` | 0 | Picks the world. Each seed gives a different layout |
| `--output` | `generated_world.sdf` | Where to write the world |
| `--spawn-count` | 3 | Drone start positions to place (1 to 5). Match it to `start.py --drones` |

**Targets**

| Option | Default | What it does |
| --- | --- | --- |
| `--target-difficulty` | `easy` | `easy`: anywhere on the floor. `medium`: near furniture. `hard`: hidden in or under furniture |
| `--min-targets` | 3 | Fewest targets in a world |
| `--extra-target-chance` | 0.1 | Chance of each further room also holding a target |
| `--group-chance` | 0.0 | Chance that one room holds a group of 2 to 4 targets |

**Appearance**

| Option | Default | What it does |
| --- | --- | --- |
| `--detail` | `full` | `basic`: furniture only. `decorated`: adds paint, floors, rugs and posters. `full`: adds props too |
| `--no-furniture` | off | Leaves the furniture out: quicker to load, and no download |
| `--colour-rooms` | off | Tints each floor by room type, to check the room types |

**Layout**

These change the building itself. Leave them at their defaults unless you are testing the generator.
[WORLD_CONSTRAINTS.md](WORLD_CONSTRAINTS.md) explains each one.

| Option | Default | What it does |
| --- | --- | --- |
| `--width`, `--depth` | 20, 15 | Building size in metres |
| `--min-room`, `--max-room` | 3, 9 | Smallest room side, and the size above which a room is always split (m) |
| `--split-chance` | 0.5 | Chance of splitting a room that is already under `--max-room` |
| `--corridor-chance` | 0.5 | Chance that a large split becomes a corridor |
| `--grid` | 0.5 | Walls snap to this grid (m) |
| `--cupboard-area` | 10.5 | Rooms this size or smaller become cupboards (m²) |
| `--extra-door-chance` | 0.2 | Chance of an extra door on each wall that doesn't need one |

### Examples

A hard search with a chance of grouped targets:

```bash
python3 generate_world.py --seed 41 --target-difficulty hard --group-chance 0.3 --output world.sdf
```

A plain world for flight tests, quick to load:

```bash
python3 generate_world.py --seed 7 --detail basic --no-furniture --output world.sdf
```

A world for five drones:

```bash
python3 generate_world.py --seed 7 --spawn-count 5 --output world.sdf
```

```bash
python3 start.py --world world.sdf --drones 5
```

## What it writes

**The world file** is a Gazebo SDF world named `generated_world`. Inside it:

- The first line after the XML header is a comment holding the generator version, the seed and every setting used.
  It is enough to make the same world again.
- Each target is a model called `target_0`, `target_1`, and so on.
- The drone start positions are frames called `drone_spawn_0`, `drone_spawn_1`, and so on. `start.py` places each
  drone on one of them.

**The terminal output** summarises the world: every room (type, position, size, doors, furniture count), every
target (its room and position, and what it is hidden in), and every drone start. For example:

```
Wrote world.sdf with 13 rooms, 14 doors and 16 walls (seed 7).
  room_0: bedroom      x=-10.0 y=-7.5 size=5.0 x 4.5 m, 1 door(s), 4 furniture
  ...
  target_0: in room_3 (bedroom) at x=-7.10 y=5.12
  ...
  drone_0: starts in room_10 at x=5.85 y=-3.90, facing 0 degrees
```

This output gives the targets' positions away, so a pilot or tester who shouldn't know where they are should not see it.

If a seed has no room that can hold every drone start, the generator stops with an error. Try another seed.

## Sharing worlds

Share the seed and any options you changed, not the `.sdf` file. The file refers to the project's own models
(props and targets) by their full path on the machine that generated it, so it won't load on another machine.
Generating from the same seed on each machine gives the identical world.

`world.sdf` and `generated_world.sdf` are ignored by git, so each person's generated worlds stay on their own
machine.

## Seeds to avoid

`used_seeds.txt` lists the seeds whose worlds made the target detector's training images. Don't use those seeds to
test or evaluate the detector or a search, because the detector has already seen those worlds.
`capture_dataset.py` adds to this file, and never captures a seed in it again.

## Other ways to use it

- **Control panel.** `python3 control_panel.py` opens a window that generates worlds, starts the simulation and
  captures datasets, with the options above as fields. It needs Tkinter (`sudo apt install python3-tk`).
- **Mission Control.** It generates worlds itself, with a random or chosen seed. When the seed is random it retries
  any seed that cannot hold every drone. See [MISSION_CONTROL.md](MISSION_CONTROL.md).
- **Dataset capture.** `capture_dataset.py` generates its own worlds to photograph. See
  [CAPTURE_DATASET_USAGE.md](CAPTURE_DATASET_USAGE.md).
- **From Python.** `generate()` builds a world in memory without writing a file:

  ```python
  import generate_world as gw

  rooms, types, walls, doors, furniture, targets, spawns, decor, notes = gw.generate(7, gw.Settings())
  ```

  `gw.Settings(target_difficulty='hard')` changes a setting, with the same names as the options above.

## Files

| File | What it holds |
| --- | --- |
| `generate_world.py` | The generator: layout, room types, doors, placement, targets, start positions and SDF output |
| `furniture_catalogue.py` | The furniture and props: their models, sizes, and the rooms each belongs in |
| `models/props/`, `models/target/` | The local prop meshes and the target model. Licences are in `models/props/CREDITS.md` |
| `used_seeds.txt` | Seeds used for detector training |
| [WORLD_CONSTRAINTS.md](WORLD_CONSTRAINTS.md) | The rules the generator follows, and what it doesn't enforce yet |
