# Generation trace

`generate_world.py --trace FILE` writes every step the generator takes to a JSON file, so the building of a world
can be animated. `animate_generation.py` turns that file into a top-down video. Both run on a Mac or the VM; neither
needs Gazebo or ROS.

```bash
python3 generate_world.py --seed 7 --target-difficulty hard --trace trace.json
python3 animate_generation.py trace.json --output generation.mp4
```

Tracing changes nothing about the world. It draws no random numbers, so the SDF is byte-for-byte the same with or
without `--trace`.

## The video

`animate_generation.py` needs matplotlib and ffmpeg (`brew install ffmpeg`). It plays these steps, about a minute in
all at the default speed:

1. Split the space (BSP), one cut at a time, corridors shown as a strip
2. Give each room a type, showing which rooms were in the running for each weighted choice
3. Join the rooms with doors: the graph of shared walls, the spanning tree taking or rejecting each wall, then the
   extra doors
4. Keep doorways clear
5. Furnish each room, with a count of pieces and placement tries
6. Decorate: floors, paint and rugs
7. Start the drones, with the direction each one faces
8. Place the targets, then the same world's targets at easy, medium and hard, with the furniture hiding each hard
   target outlined

| Option | Meaning |
| --- | --- |
| `--output` | Video file (default `generation.mp4`) |
| `--size` | Pixels, `WIDTHxHEIGHT` (default `1920x1080`) |
| `--speed` | `2` plays twice as fast, `0.5` half as fast |
| `--stills DIR` | Also save a PNG at the end of each step, for slides |

Seeds with about 10 to 14 rooms and a corridor or two read best. Try a few with `--stills` and look at the PNGs before
rendering the full video.

## File format

The top level:

| Key | Contents |
| --- | --- |
| `generator_version`, `seed`, `settings` | What made the world |
| `building` | `width`, `depth`, `wall_height`, `wall_thickness`, `door_width`, `door_height`, `door_clearance` (m) |
| `room_colours` | The generator's RGB tint for each room type (0 to 1) |
| `models` | For each model used: `size`, `centre`, `base`, `back`, `top`, and either `fuel` (its Fuel link) or `mesh` (a path in this repo) with the `roll` and `scale` it needs |
| `events` | Every step, in the order the generator took them (below) |
| `final` | The finished rooms (`rect`, `type`), doors and any notes about rooms that changed type |
| `targets_by_difficulty` | The targets this same world gets at `easy`, `medium` and `hard` |

Rectangles are `[x, y, width, depth]` with x, y the minimum corner. Footprints (`rect` on furniture and targets) are
`[x0, y0, x1, y1]`. Poses are `[x, y, z, roll, pitch, yaw]` for the model origin, exactly as in the SDF. Positions are
in metres in the world frame, with the building centred on the origin.

Each event has an `event` key. In order:

| Event | When | Fields |
| --- | --- | --- |
| `stage` | Start of each stage | `name`: `layout`, `types`, `doors`, `walls`, `furniture`, `spawns`, `targets`, `decor` |
| `split` | An area is cut | `rect`, `axis` (`x`: a wall at x = `at`), `at` (one value, or two for a corridor), `corridor`, `forced` (the area was over the maximum size), `depth`, `walls` (names of the walls made) |
| `room` | An area becomes a room | `room` (its index), `rect`, `depth`, `why` |
| `type` | A room gets or loses a type | `room`, `kind` (`null` when a cupboard or corridor is undone), `why`; weighted choices also have `candidates` and `weights` |
| `type_counts` | Before the ordinary types are chosen | `rooms` still untyped, `counts` of each type to place |
| `shared_walls` | Before doors | `walls`: every wall long enough for a door, with `rooms`, `axis`, `coord`, `lo`, `hi`, its random `weight`, and `open` (false if it touches a cupboard or bathroom) |
| `tree_edge` | Each wall the spanning tree considers, lightest first | `wall` (index into `shared_walls`), `rooms`, `weight`, `taken`, `why` |
| `door` | Each door, in the order chosen | `door`, `wall`, `rooms`, `axis`, `coord`, `centre`, `why` |
| `wall` | Each wall, finished | `name`, `line` `[x0, y0, x1, y1]`, `outer`, `boxes` (`[[centre], [size]]`, with doorways cut out) |
| `furniture` | Each piece, room by room in placing order | `name` (as in the SDF), `room`, `model`, `prop`, `placement`, `tries`, `pose`, `rect`, `bottom`, `top`, `on` (the piece it stands on) |
| `spawn` | Each drone | `drone`, `room`, `x`, `y`, `yaw` |
| `target` | Each target | `target`, `room`, `difficulty`, `model`, `pose`, `rect`, `bottom`, `top`, `on` (the furniture hiding it), `hiding` |
| `decor` | Each decoration | `name`, `room`, `kind` (`floor`, `paint`, `rug`, `poster`), `boxes` (`[[centre], [size], [rgb]]`) |

Furniture that is tried and does not fit is not recorded, only the number of `tries` the piece that fitted needed.
`--no-furniture` leaves furniture out of the SDF but not out of the trace.

## The 3D video

`render_generation_3d.py` shows the same steps as the 2D video, in the same order, in 3D: about 90 seconds at the
default speed. A band at the top gives each step's title, a line saying what is happening, and a counter, and each
step pauses when it is done:

0. The floor and outer walls of the building.
1. **Split the space:** each cut lights up the area being split, then its wall grows along the cut. Corridor strips are
   tinted, and the line says whether the area had to be split or was split by chance.
2. **Give each room a type:** corridors and cupboards first, then the type counts, then each weighted choice, with the
   candidate rooms outlined more thickly the likelier they were. Undone types disappear again. Each room gets a coloured
   floor and a label.
3. **Join the rooms with doors:** a graph of every shared wall floats above the rooms. The spanning tree takes walls in
   green or rejects them in red, extra doors turn orange, and each doorway is cut into its wall with a flash.
4. **Keep doorways clear:** the clear area on each side of every door.
5. **Furnish each room:** the camera swings down while the furniture and props drop in, with a count of pieces and tries.
6. **Decorate:** floors, paint, rugs and posters replace the type colours.
7. **Start the drones:** the camera moves in on the start room as the three PX4 x500s land, each with a line on the
   floor showing the clear flight it faces.
8. **Place the targets:** from overhead, each with a ring, and the furniture hiding it outlined.
9. **Target difficulty:** the same world's targets at easy, medium and hard.
10. **Hidden:** the camera moves in on a hidden target. For furniture with a back, such as a bookshelf, it looks into
    the open front.

The captions are drawn onto the frames by ffmpeg after rendering, so after changing their wording in the script,
`--captions-only` redoes the video in a few minutes without rendering again.

It runs inside Blender (tested with 5.3), not `python3`:

```bash
/Applications/Blender.app/Contents/MacOS/Blender -b -P render_generation_3d.py -- trace.json \
    --fuel ~/fuel --px4-models ~/px4_models --output presentation/generation_3d.mp4 --stills presentation/generation_3d_stills
```

| Option | Meaning |
| --- | --- |
| `--fuel` | A copy of `~/.gz/fuel` from a machine that has run a world. Models it cannot find are drawn as grey boxes of their measured size |
| `--px4-models` | A copy of PX4's `x500` and `x500_base` models, for the drones as `px4_demo/drone.sdf` builds them, lidar mast included. Without it the drones are simple stand-ins |
| `--output` | Video file. Its frames go in a folder beside it, named after it with `_frames` (several GB at 1080p) |
| `--speed` | `2` plays twice as fast, `0.5` half as fast |
| `--stills DIR` | Also save a PNG, with captions, at the end of each step, for slides |
| `--size` | Pixels, default `1920x1080` |
| `--samples` | Eevee samples per pixel, default 32; 8 is enough for checking |
| `--frames 151,451` or `892-1486` | Render only these frames as PNGs, without captions, into the frames folder, to check the look quickly (30 frames a second, so frame 451 is 15 s in) |
| `--save-blend FILE` | Also save the scene, to open in Blender and adjust the camera or lighting by hand |
| `--no-captions` | Leave the titles out, to add your own in the slides |
| `--captions-only` | Reuse the frames already rendered for `--output` and only redo the captions |

On an M-series Mac the full 1080p render takes about 30 minutes; `--size 640x360 --samples 4` takes about 8, for checking.

### Getting the Fuel models onto a Mac

Gazebo downloads the furniture into `~/.gz/fuel` on the VM. Copy it across:

```bash
rsync -a alex@192.168.64.5:.gz/fuel/ ~/fuel/
```

Blender 5 cannot import Collada (`.dae`), which 7 of the models use (Armchair, Backpack, Bathtub, Bed, Dining Chair,
Oven, Refrigerator). The script reads a `.glb` beside each `.dae` instead. `dae_to_glb.cpp` makes them with assimp, which
Gazebo already installs on the VM:

```bash
scp dae_to_glb.cpp alex@192.168.64.5:/tmp/
ssh alex@192.168.64.5 'g++ -O2 -o /tmp/dae_to_glb /tmp/dae_to_glb.cpp -lassimp && cd ~/.gz/fuel && find . -iname "*.dae" -print0 | xargs -0 /tmp/dae_to_glb'
rsync -a alex@192.168.64.5:.gz/fuel/ ~/fuel/
```

The drones are PX4's x500, which comes with PX4-Autopilot on the VM rather than from Fuel. Copy its two model
folders, converting its `.dae` meshes the same way:

```bash
ssh alex@192.168.64.5 'mkdir -p /tmp/px4_models && cp -r ~/Code/PX4-Autopilot/Tools/simulation/gz/models/x500 ~/Code/PX4-Autopilot/Tools/simulation/gz/models/x500_base /tmp/px4_models/ && cd /tmp/px4_models && find . -iname "*.dae" -print0 | xargs -0 /tmp/dae_to_glb'
rsync -a alex@192.168.64.5:/tmp/px4_models/ ~/px4_models/
```

Bookshelf, Cabinet and Table are made of boxes and cylinders in their `model.sdf` rather than meshes, and are built from
those, with the bookshelf and table wood textures.
