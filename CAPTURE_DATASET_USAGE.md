# Capturing a dataset

`capture_dataset.py` generates worlds, opens each one in Gazebo without a window, moves a camera around and saves
images. It uses as many worlds as it needs to reach the number of images you ask for.

Opening a world in Gazebo is the slow part, so the script first plans up to 3000 unused seeds (`--scan`, about a minute)
and then opens the world that covers the most of what is still needed, again and again. Rare classes, found at most
once per world (such as a chandelier, a toaster, the kitchen or the dining room), get up to 8 images of each object
instead of `--per-target`, so their last few images don't each need another world. In plan-only tests this cut all
44 object classes at 50 images each from 41 worlds to 10, and all 7 room types at 100 each from 41 worlds to 15.

The first argument is what to photograph: `objects` or `rooms` (`--count` is required), or `targets` for a YOLO
dataset of the search targets seen from the drone (see [Target dataset](#target-dataset-yolo)).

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
| `--split` | `train`, `val` or `test` | `train` |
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
| `train` | 0 to 39999 |
| `val` | 40000 to 49999 |
| `test` | 50000 upwards |

The validation range used to be part of `train`. Seeds already used there stay in `used_seeds.txt`, so they won't
be reused.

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

- `objects` and `rooms` labels are folder names only. There are no bounding boxes or masks. `targets` has boxes.
- An object image can show other furniture, and only the object's centre is guaranteed to be in frame.
- Room and furniture images can also show a search target. Use `search_targets_in_room` to find or drop them; it
  counts targets in the room, not whether one is actually in view.
- Worlds from generator version 0.12 have a ceiling. Earlier images show sky where the ceiling would be.
- Capture uses the default world settings, apart from `--detail` and `--target-difficulty`. Seeds that can't
  produce a valid world are skipped.
- Gazebo restarts for each world, and rendering is slow without a GPU.

## Target dataset (YOLO)

`targets` makes a dataset for training a YOLO detector of the search target, as the drone's camera sees it. One run
makes all three splits (80% train, 10% val, 10% test by default). Running it again carries on where it stopped.

```bash
python3 capture_dataset.py targets                       # 2500 images, camera as drone.sdf
python3 capture_dataset.py targets --drone-sdf drone.sdf --render-engine ogre
python3 capture_dataset.py targets --total 300 --plan-only
```

The control panel has the same options on its **Target dataset (YOLO)** tab. **Copy from drone SDF** fills in the
camera from the drone file named next to it.

### How views are chosen

- **Drone pose:** the drone hovers in free space (0.45 m from walls and furniture), at a random height (`--altitude`,
  0.8 to 2.0 m), facing any way. The camera is on a gimbal, so the drone stays level and only the camera tilts, within
  `--gimbal-pitch` (0 to 60° below flat).
- **Not centred:** a view aimed at a target puts it anywhere within the middle 90% of the image (`AIM_SPREAD`),
  so it is often off-centre and sometimes cut off at an edge.
- **Candidate views:** each world tries 30 views per target, spread over the three distances, plus views of pairs of
  targets in the same room, views of lookalike props, and 40 random views. A drone can look through a doorway into
  the next room.
- **Placement:** each world's target difficulty is picked at random (`--difficulty-mix`, 40% easy, 30% medium, 30%
  hard). Easy puts targets anywhere on free floor, medium near furniture, and hard inside furniture.
- **Groups:** 35% of worlds (`--group-chance`) have a room with 2 to 4 targets, for images with several in view.
- **Choosing:** from each world, up to 8 views (`--per-world`) are chosen, the ones that most fill categories still
  below their quota. Two views in one world are at least 0.75 m apart or turned 40° apart, and one target is labelled
  in at most 2 images per world. Six worlds are planned ahead (`--pool`), and the most useful is opened first.

### Labels

- Every target that could be in view is moved under the floor and the view rendered again. Its box is around the
  pixels that change, so it covers **only the visible part**, from the real furniture meshes, with `ogre` or `ogre2`.
- A target is labelled if at least 12 pixels change and the box is at least 6 px on its longest side (`--min-box`).
- If a target shows fewer pixels than that (but more than 2), the image is dropped, so no image has a target that is
  visible but not labelled.
- An image with no visible target is a negative, with an empty label file.
- **Not checked yet:** the target's own shadow is part of what changes, so a box can reach over its shadow, but only
  within the area the whole target would cover in the image.

### Categories

Quotas are for the whole dataset and split by `--split-ratio`. A quota is shared equally by its bins, and one image
counts towards every bin it fits. Once every quota is met, remaining images keep the bins balanced. If a bin is still
short at the total, up to 5% more images can be taken to fill it.

| Category | Bins | Quota (of 2500) | How it is measured |
| --- | --- | --- | --- |
| `angle` | front, front_left, left, back_left, back, back_right, right, front_right | 400 | Which side of the target the camera is on, in 45° steps |
| `distance` | close, medium, far | 400 | Camera to target centre: below 1.5 m, 1.5 to 3.5 m, above 3.5 m (`--distance-bins`) |
| `position` | centre, wall, corner, door, bed | 300 | Target over 1 m from every wall; under 0.5 m from a wall; under 0.7 m from two; under 1 m from a doorway; in or under 0.5 m from a bed |
| `occluded` | occluded | 300 | At least 15% of the target's in-frame surface is hidden behind something |
| `background` | each room type | 250 | The room the drone is in |
| `multiple` | multiple | 150 | Two or more labelled targets |
| `negative` | empty, lookalike | 450 (2/3 empty) | No visible target. Lookalike: a prop that could be mistaken for one (teddy, backpack, plant, floor lamp, guitar, bin, vase or bottle) is within 4 m and in plain sight |

Quotas scale with `--total`. Change one with, for example, `--quota multiple=300`. The target has a single pose.
Each target's `placement` (standing, lying, poking out of a bed, or `placed` at a hand-placed spot from `hiding_spots.json`) is recorded, but isn't a category.

`TARGET_FRONT_YAW` in `target_views.py` sets which way the target faces. It was worked out from the mesh's shape, not
by looking. Check that a `front` image shows the face.

### Options

| Option | Meaning | Default |
| --- | --- | --- |
| `--total` | Images across all splits | 2500 |
| `--quota CATEGORY=N` | A category's images across all splits; repeatable | See above |
| `--split-ratio TRAIN VAL TEST` | Shares of the total | 0.8 0.1 0.1 |
| `--splits` | Splits to make this run | All three |
| `--per-world` | Most images from one world | 8 |
| `--min-box` | Smallest box, in px on its longest side | 6 |
| `--distance-bins CLOSE FAR` | Metres | 1.5 3.5 |
| `--max-distance` | Furthest an aimed view is from its target, m | 8 |
| `--pool` | Worlds planned ahead | 6 |
| `--drone-sdf` | Read the image size, field of view, clip and mount from this drone file's camera | Off (defaults match `drone.sdf`) |
| `--camera-sensor` | Which camera in the drone file, by name | The first one |
| `--image-size W H`, `--fov`, `--clip NEAR FAR`, `--camera-mount X Y Z` | Override the camera. `--fov` in degrees | 320 240, 68.75, 0.1 30, 0.2 0 -0.02 |
| `--gimbal-pitch MIN MAX` | Degrees below flat | 0 60 |
| `--altitude MIN MAX` | Height of the drone's centre, m | 0.8 2.0 |
| `--difficulty-mix EASY MEDIUM HARD` | Weights | 0.4 0.3 0.3 |
| `--group-chance` | Chance that a world has a group of 2 to 4 targets | 0.35 |
| `--detail`, `--output`, `--used-seeds`, `--render-engine`, `--plan-only` | As for the other modes | |

A plan of all 2500 images takes about a minute and uses about 355 worlds, about 7 images each.

### Output

```text
dataset/targets/
  dataset.yaml                 train/val/test image folders; class 0: target
  images/train/seed000123_04.png
  labels/train/seed000123_04.txt
  metadata/train.jsonl
  summary.json                 images in each category bin against its quota, per split
```

Each label line is `0 x_centre y_centre width height`, as fractions of the image size. Each metadata line holds:

- `kind`: `positive` or `negative`; `tags`: the category bins it counts towards; `lookalike` for a lookalike negative.
- `drone`: the drone's centre and heading.
- `camera`: the camera's position, `roll` (0), `pitch` (radians below flat), `yaw` and quaternion (x, y, z, w; Gazebo
  camera frame, x forward), plus its pixel focal lengths and centre (`fx`, `fy`, `cx`, `cy`), clip and mount.
- `targets`: every target in the world, whether in view or not, with its model pose (`x`, `y`, `z`, `yaw`, `pitch`),
  `centre`, room, placement, position tags, and, if in view, its `box` (px), `yolo` box, changed `pixels`,
  `distance`, `angle`, the shares of it in frame, visible and hidden, and the furniture hiding it.
- The seed, generator version, render engine, detail level, target difficulty and room.

Splits use separate seed ranges, so the same world is never in two splits.

### Not tested yet

This mode has been tested without Gazebo, with a stand-in that draws the planned boxes. It hasn't yet rendered a real
image. The first real run should check:

- that Gazebo lets `set_pose` move the targets, which are static models (the capture camera is moved the same way);
- that two renders of the same view are identical, so only the target's pixels change;
- that boxes sit on the targets, and that a `front` image shows the target's face.

```bash
python3 capture_dataset.py targets --total 20 --splits train --used-seeds /tmp/test_seeds.txt --output /tmp/yolo_test
```

### Training the detector

`train_target_detector.py` fine-tunes Ma's `best_optimized.pt` on this dataset as it is: no reorganising, since the
capture already writes YOLO labels, splits and `dataset.yaml`. It needs `ultralytics` (for example
`mission_planner_handoff/.venv-yolo`) but not Gazebo, so the dataset can be copied to a machine with a GPU. It uses CUDA,
then Apple MPS, then the CPU.

```bash
python3 train_target_detector.py --data dataset/targets/dataset.yaml --check    # counts and label checks only
python3 train_target_detector.py --data dataset/targets/dataset.yaml            # 50 epochs, early stop after 10
```

Options: `--epochs`, `--patience`, `--imgsz` (640, the planner's default), `--batch` (lower it if memory runs out),
`--device`, `--name`, `--base` (default `mission_planner_handoff/model_weights/best_optimized.pt`; `yolov8n.pt`
starts from the public weights), and `--resume .../weights/last.pt` to carry on a stopped run.

The run goes to `mission_runs/training/<name>/`. Its `report.json` holds the dataset counts, settings, versions,
precision, recall, mAP50 and mAP50-95 on val and test, and the checkpoint's SHA-256. To install the checkpoint, paste
that SHA-256 into `CHAMELEON_WEIGHT_SHA` in `mission_planner_handoff/handoff/tools/provision.py`, then, inside
`mission_planner_handoff`:

```bash
python3 handoff/tools/provision.py --chameleon-weights ../mission_runs/training/chameleon_v1/weights/best.pt
```

This installs `model_weights/chameleon_best.pt` and the report beside it as `chameleon_best.json`. `start_search.sh
--scene generated` then uses this checkpoint unless `--weights` is given, and Mission Control's Room Search (generated
world) demo checks for it and shows its test metrics. The live detector accepts either `0: game_figure` (MA52) or
`0: target`.

## Common problems

| Message | Meaning | What to do |
| --- | --- | --- |
| `Color values were clamped` | Four Fuel models set a colour above 1 | Ignore it |
| `libEGL warning` | No GPU, so Gazebo is rendering in software | Ignore it, but expect slow rendering |
| `No image from the camera` | Gazebo isn't producing camera images | Check the Gazebo output above it, and that rendering works |
| `Could not move the camera` | Gazebo rejected or didn't answer the move | Check the Gazebo output above it |
| `No planned world has a valid shot for` | No planned seed has a shot of what's still needed: the camera settings make the shots impossible (such as a steep fixed `--pitch`), or the class doesn't appear at this `--detail` | Change the camera settings, or use `--detail full` for props |
| `Ran out of train seeds` | Every seed in the split's range is used | Decide with the team how to extend the range |
| `Could not move target_0` | Gazebo rejected moving a target (target mode) | Check the Gazebo output above it |
| `image(s) dropped` | A target showed too little to label clearly (target mode) | Nothing; the planner takes another view |
