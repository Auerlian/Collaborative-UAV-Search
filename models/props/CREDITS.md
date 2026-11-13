# Prop credits

## Stored here (Poly Haven, CC0)

The folders in `models/props/` are glTF models with 1k textures from [Poly Haven](https://polyhaven.com), released
under CC0. No credit is required, but they are listed here so their source is clear.

| Folder | Poly Haven page |
| --- | --- |
| `potted_plant_04` | https://polyhaven.com/a/potted_plant_04 (also used scaled up as a large plant) |
| `hanging_picture_frame_01` | https://polyhaven.com/a/hanging_picture_frame_01 |
| `hanging_picture_frame_02` | https://polyhaven.com/a/hanging_picture_frame_02 |
| `wall_clock` | https://polyhaven.com/a/wall_clock |
| `Television_01` | https://polyhaven.com/a/Television_01 |
| `Ukulele_01` | https://polyhaven.com/a/Ukulele_01 (used scaled up as a guitar) |
| `vintage_electric_kettle` | https://polyhaven.com/a/vintage_electric_kettle |
| `wooden_bowl_01` | https://polyhaven.com/a/wooden_bowl_01 |
| `ceramic_vase_01` | https://polyhaven.com/a/ceramic_vase_01 |
| `alarm_clock_01` | https://polyhaven.com/a/alarm_clock_01 |
| `all_purpose_cleaner` | https://polyhaven.com/a/all_purpose_cleaner |
| `side_table_01` | https://polyhaven.com/a/side_table_01 |

## From Gazebo Fuel (stored in `models/fuel/`)

These are copies of Gazebo Fuel models at the versions pinned in `furniture_catalogue.py`, downloaded by
`fetch_fuel_models.py` without their preview thumbnails. Changes from the originals: `model.sdf` and `.mtl` files
use relative file paths, and textures larger than 1024 px were shrunk to 1024 px so Gazebo loads worlds quickly. CC-BY 4.0 allows sharing copies like this, with credit; these models need crediting in
the project report.

| Model | Owner | Licence |
| --- | --- | --- |
| NormalBed, BedsideTable, Drawer, Toilet, Bathtub, Refrigerator, Oven, KitchenCountertop, KitchenSink, Dining Chair, Sofa, Armchair, CoffeeTable, TVStand, SquareShelf | OpenRobotics | CC-BY 4.0 |
| Table, Cabinet, Bookshelf | OpenRobotics | CC0 |
| LampAndStand, TrashBin | OpenRobotics | CC-BY 4.0 |
| Backpack | OpenRobotics | CC0 |
| Threshold_Dinner_Plate_Square_Rim_White_Porcelain | GoogleResearch (Google Scanned Objects) | CC-BY 4.0 |

## Made here

Wall paint, floor finishes, rugs, mats and posters are coloured boxes made by `generate_world.py`, and the mirror,
ceiling light and cardboard box are box-built models defined in `furniture_catalogue.py`, so they have no outside
source.
