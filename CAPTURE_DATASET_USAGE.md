# Capturing a dataset

`capture_dataset.py` generates worlds, opens each one in Gazebo without a window, moves a camera around and saves
images. It uses as many worlds as it needs to reach the number of images you ask for.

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
| `--per-target` | Images of each individual object or room before moving on | 3 |
| `--image-size W H` | Image size in pixels | 320 240 |
| `--fov` | Horizontal field of view in degrees | About 69 |
| `--pitch` | Degrees below flat, or two values for a random range | Objects: aimed at the object. Rooms: about 20 |
| `--camera-height` | Metres above the floor, or two values for a random range. Must stay below the 2.5 m walls | 0.5 to 1.8 |
| `--output` | Dataset folder | `dataset` |
| `--used-seeds` | Seed tracking file | `used_seeds.txt` |
| `--detail` | How dressed the rooms are: `basic`, `decorated` or `full`. Props only appear at `full`, so asking for one at a lower level finds none | `full` |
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
- Seeds are chosen lowest first. A seed is recorded once its world has loaded, just before its first image.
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

`subject_box` gives where the subject is, in world coordinates (metres and radians, like `camera`):

| Field | Meaning |
| --- | --- |
| `x`, `y`, `z` | Centre of the subject's bounding box. Items on furniture, on walls or on the ceiling have a higher `z` |
| `yaw` | How far the box is turned about the vertical axis |
| `size_x`, `size_y`, `size_z` | Size of the box along its own axes, before turning |

For an object, the box is the model's measured bounding box. For a room, it is the room's floor area and the wall
height, with `yaw` 0.

Example line (wrapped here):

```json
{"image": "objects/Bed/seed000005_room7_001.png", "label": "Bed", "seed": 5, "generator_version": "0.11",
 "room": 7, "room_type": "bedroom", "search_targets_in_room": 0, "subject": "room_7_bed_0",
 "subject_box": {"x": -3.695, "y": 5.684, "z": 0.385, "yaw": 1.5708, "size_x": 2.26, "size_y": 2.47, "size_z": 0.77},
 "camera": {"x": -1.399, "y": 3.994, "z": 0.839, "yaw": 2.507, "pitch": 0.1579, "fov": 1.2, "width": 320, "height": 240}}
``` `dataset/` is ignored by git.

## Limitations

- Labels are folder names only. There are no bounding boxes or masks.
- An object image can show other furniture, and only the object's centre is guaranteed to be in frame.
- Room and furniture images can also show a search target. Use `search_targets_in_room` to find or drop them; it
  counts targets in the room, not whether one is actually in view.
- Worlds from generator version 0.12 have a ceiling. Earlier images show sky where the ceiling would be.
- Capture always uses the default world settings. Seeds that can't produce a valid world are skipped.
- Gazebo restarts for each world, and rendering is slow without a GPU.

## Common problems

| Message | Meaning | What to do |
| --- | --- | --- |
| `Color values were clamped` | Four Fuel models set a colour above 1 | Ignore it |
| `libEGL warning` | No GPU, so Gazebo is rendering in software | Ignore it, but expect slow rendering |
| `No image from the camera` | Gazebo isn't producing camera images | Check the Gazebo output above it, and that rendering works |
| `Could not move the camera` | Gazebo rejected or didn't answer the move | Check the Gazebo output above it |
| `worlds in a row had no valid shot` | The camera settings make the shots impossible, such as a steep fixed `--pitch` | Change `--pitch` or `--camera-height` |
| `Ran out of training seeds` | Every seed from 0 to 49999 is used | Decide with the team how to extend the range |
