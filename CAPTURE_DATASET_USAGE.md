# Capturing a dataset

`capture_dataset.py` generates worlds, opens each one in Gazebo without a window, moves a camera around and saves
images. It uses as many worlds as it needs to reach the number of images you ask for.

Opening a world in Gazebo is the slow part, so the script first plans up to 3000 unused seeds (`--scan`, about a minute)
and then opens the world that covers the most of what is still needed, again and again. Rare classes, found at most
once per world (such as a chandelier, a toaster, the kitchen or the dining room), get up to 8 images of each object
instead of `--per-target`, so their last few images don't each need another world. In plan-only tests this cut all
44 object classes at 50 images each from 41 worlds to 10, and all 7 room types at 100 each from 41 worlds to 15.

The first argument is what to photograph: `objects` or `rooms`. `--count` is required.

Use Ubuntu 24.04 with ROS 2 Jazzy and `ros-jazzy-ros-gz`, as described in the [README](README.md), and run it from this
folder. `--plan-only` also runs without Gazebo or ROS.

> **Status:** `capture_dataset.py` has not yet taken a real image in Gazebo. Its shot planning and file saving have
> been tested without Gazebo. Do the [first test](#first-test) before relying on it.

## First test

This writes to a throwaway seed file so it doesn't use up real seeds. The first run also downloads the furniture.

```bash
python3 capture_dataset.py objects --assets Sofa --count 3 --used-seeds /tmp/test_seeds.txt
```

Look in `dataset/train/objects/Sofa/`. The three images should differ and show a sofa.

## Objects

Every model and the search target, 200 images each:

```bash
python3 capture_dataset.py objects --count 200
```

Only some models. Names ignore case, and an underscore can replace a space:

```bash
python3 capture_dataset.py objects --assets Sofa "Dining Chair" Toilet --count 200
```

Models (props included):

`Armchair`, `Backpack`, `Bathtub`, `Bed`, `BedsideTable`, `Black_and_Decker_TR3500SD_2Slice_Toaster`, `Bookshelf`,
`Cabinet`, `Chandelier_01`, `CoffeeTable`, `Dining Chair`, `Drawer`, `KitchenCountertop`, `KitchenSink`,
`LampAndStand`, `Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige`, `NormalBed`, `Oven`, `Refrigerator`, `Sofa`,
`SquareShelf`, `TVStand`, `Table`, `Target`, `Television_01`, `Threshold_Dinner_Plate_Square_Rim_White_Porcelain`,
`Toilet`, `TrashBin`, `Ukulele_01`, `alarm_clock_01`, `all_purpose_cleaner`, `cardboard_box_01`, `ceramic_vase_01`,
`hanging_picture_frame_01`, `hanging_picture_frame_02`, `modern_ceiling_lamp_01`, `ornate_mirror_01`,
`potted_plant_02`, `potted_plant_04`, `side_table_01`, `vintage_electric_kettle`, `wall_clock`, `wicker_basket_02`,
`wooden_bowl_01`.

`Target` is the search target. Every world has at least three, so it's quick to collect:

```bash
python3 capture_dataset.py objects --assets target --count 500
```

## Rooms

Every room type, 100 images each:

```bash
python3 capture_dataset.py rooms --count 100
```

Only some types:

```bash
python3 capture_dataset.py rooms --types bedroom kitchen --count 100
```

Room types: `bathroom`, `bedroom`, `corridor`, `cupboard`, `dining_room`, `kitchen`, `living_room`.

## Camera settings

```bash
python3 capture_dataset.py objects --count 100 --image-size 640 480 --fov 70 --pitch 10 30 --camera-height 0.8 1.5
```

## All options

| Option | Meaning | Default |
| --- | --- | --- |
| `--assets` | Models to photograph (`objects` only) | All |
| `--types` | Room types to photograph (`rooms` only) | All |
| `--count` | Images of each model or room type | Required |
| `--split` | `train` or `test` | `train` |
| `--per-target` | Images of each individual object or room before moving on. Rare classes get up to 8 | 3 |
| `--scan` | Unused seeds to plan before capturing; the most useful are opened first. More seeds means fewer worlds but a longer wait at the start | 3000 |
| `--image-size W H` | Image size in pixels | 320 240 |
| `--fov` | Horizontal field of view in degrees | About 69 |
| `--pitch` | Degrees below flat, or two values for a random range | Objects: aimed at the object. Rooms: about 20 |
| `--camera-height` | Metres above the floor, or two values for a random range. Must stay below the 2.5 m walls | 0.5 to 1.8 |
| `--output` | Dataset folder | `dataset` |
| `--used-seeds` | Seed tracking file | `used_seeds.txt` |
| `--target-difficulty` | How hidden the search targets are: `easy`, `medium` or `hard` (see `WORLD_CONSTRAINTS.md`). For a hidden target the camera only goes where the hiding place can be seen from, such as above the bed or in front of the shelf | `easy` |
| `--detail` | How dressed the rooms are: `basic`, `decorated` or `full`. Props only appear at `full`, so asking for one at a lower level finds none | `full` |
| `--render-engine` | Gazebo render engine, such as `ogre` when the VM uses the Mac's graphics. The control panel's setting is passed here | Gazebo's own, `ogre2` |
| `--plan-only` | Summarise the shots without Gazebo, and without recording seeds | Off |

The image size and field of view defaults match the drone's camera. To see how many worlds a run will need without
starting Gazebo:

```bash
python3 capture_dataset.py objects --count 50 --plan-only
```

## Training and test seeds

| Split | Seeds |
| --- | --- |
| `train` | 0 to 49999 |
| `test` | 50000 upwards |

- A seed listed in `used_seeds.txt` is never captured again, across runs, modes and splits.
- Commit `used_seeds.txt` so the team shares it.
- Two people capturing at the same time will pick the same seeds. Take turns, then share the updated file.
- Seeds are chosen by how much they cover, not in order, so the used seeds won't be consecutive. A seed is recorded
  once its world has loaded, just before its first image. Seeds that were planned but not opened stay unused.
- Each run adds `--count` new images. It doesn't count images already in the folder.

## Output

```text
dataset/
  train/
    metadata.jsonl
    objects/
      Sofa/
        seed000006_room3_000.png
    rooms/
      bedroom/
        seed000012_room1_004.png
```

The folder name is the label. `metadata.jsonl` has one line per image, with its path, label, seed, generator version,
room, subject (the room or model's name in the world), camera pose, and `search_targets_in_room`: how many search
targets are in the same room.

`position` gives where the subject is, in metres, rounded to match what `generate_world.py` prints for the same seed:

| Subject | Fields | Matches the generator's line |
| --- | --- | --- |
| Object or target | `x`, `y`: the model's origin | `target_0: in room_5 (bathroom) at x=0.79 y=-3.30` |
| Room | `x`, `y`: the room's corner with the lowest x and y; `width`, `depth`: its size | `room_5: bathroom x=0.5 y=-4.0 size=3.0 x 3.5 m` |

Example line (wrapped here):

```json
{"image": "objects/Target/seed000007_room1_000.png", "label": "Target", "seed": 7, "generator_version": "0.14",
 "room": 1, "room_type": "living_room", "search_targets_in_room": 1, "subject": "target_0",
 "position": {"x": -6.52, "y": -2.69},
 "camera": {"x": -6.51, "y": -1.566, "z": 1.75, "yaw": -1.7678, "pitch": 0.8238, "fov": 1.2, "width": 320, "height": 240}}
```

Images captured before this change have a `subject_box` field instead, with the bounding box centre, yaw and size.

`dataset/` is ignored by git.

## Limitations

- Labels are folder names only. There are no bounding boxes or masks.
- An object image can show other furniture, and only the object's centre is guaranteed to be in frame.
- Room and furniture images can also show a search target. Use `search_targets_in_room` to find or drop them; it
  counts targets in the room, not whether one is actually in view.
- Worlds from generator version 0.12 have a ceiling. Earlier images show sky where the ceiling would be.
- Capture uses the default world settings, apart from `--detail` and `--target-difficulty`. Seeds that can't
  produce a valid world are skipped.
- Gazebo restarts for each world, and rendering is slow without a GPU.

## Common problems

| Message | Meaning | What to do |
| --- | --- | --- |
| `Color values were clamped` | Four Fuel models set a colour above 1 | Ignore it |
| `libEGL warning` | No GPU, so Gazebo is rendering in software | Ignore it, but expect slow rendering |
| `No image from the camera` | Gazebo isn't producing camera images | Check the Gazebo output above it, and that rendering works |
| `Could not move the camera` | Gazebo rejected or didn't answer the move | Check the Gazebo output above it |
| `No planned world has a valid shot for` | No planned seed has a shot of what's still needed: the camera settings make the shots impossible (such as a steep fixed `--pitch`), or the class doesn't appear at this `--detail` | Change the camera settings, or use `--detail full` for props |
| `Ran out of train seeds` | Every seed from 0 to 49999 is used | Decide with the team how to extend the range |
