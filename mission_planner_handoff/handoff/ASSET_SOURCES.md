# Separately obtained scene and asset rights

The MA52 source scene, human models, furniture, meshes and textures are NOT included in this repository archive. Obtain the original package from its owner for private local use, and verify rights before any public redistribution. The package checksum manifest expected by the installer has SHA-256 `ebcc021bf3ab383ce8908ccf2bea790215a710566e263c71894cf01814aebc6d`.

The provided source package has no top-level project/world/person-model license found in this audit. Its `fuel_17/model.config` attributes the original refrigerator geometry to Zlat under CC BY-NC 4.0, which includes a non-commercial restriction. The scene also includes assets with CC BY 4.0 attribution and CC0 indications; many other asset rights remain unverified. Do not treat Fuel hosting as proof of a uniform license.

Poly Haven props are documented in the supplied `source/EnvGen/models/props/CREDITS.md` as CC0; consult https://polyhaven.com/license and preserve the original credits. Exact Fuel source references from the supplied provenance follow.

| Package folder | Original Fuel reference |
|---|---|
| `assets/fuel_00` | https://fuel.gazebosim.org/1.0/googleresearch/models/black_and_decker_tr3500sd_2slice_toaster/1 |
| `assets/fuel_01` | https://fuel.gazebosim.org/1.0/googleresearch/models/lovable_huggable_cuddly_boutique_teddy_bear_beige/1 |
| `assets/fuel_02` | https://fuel.gazebosim.org/1.0/openrobotics/models/armchair/2 |
| `assets/fuel_03` | https://fuel.gazebosim.org/1.0/openrobotics/models/backpack/3 |
| `assets/fuel_04` | https://fuel.gazebosim.org/1.0/openrobotics/models/bathtub/1 |
| `assets/fuel_05` | https://fuel.gazebosim.org/1.0/openrobotics/models/bed/1 |
| `assets/fuel_06` | https://fuel.gazebosim.org/1.0/openrobotics/models/bedsidetable/2 |
| `assets/fuel_07` | https://fuel.gazebosim.org/1.0/openrobotics/models/bookshelf/4 |
| `assets/fuel_08` | https://fuel.gazebosim.org/1.0/openrobotics/models/cabinet/3 |
| `assets/fuel_09` | https://fuel.gazebosim.org/1.0/openrobotics/models/coffeetable/2 |
| `assets/fuel_10` | https://fuel.gazebosim.org/1.0/openrobotics/models/dining%20chair/1 |
| `assets/fuel_11` | https://fuel.gazebosim.org/1.0/openrobotics/models/drawer/2 |
| `assets/fuel_12` | https://fuel.gazebosim.org/1.0/openrobotics/models/kitchencountertop/3 |
| `assets/fuel_13` | https://fuel.gazebosim.org/1.0/openrobotics/models/kitchensink/2 |
| `assets/fuel_14` | https://fuel.gazebosim.org/1.0/openrobotics/models/lampandstand/3 |
| `assets/fuel_15` | https://fuel.gazebosim.org/1.0/openrobotics/models/normalbed/2 |
| `assets/fuel_16` | https://fuel.gazebosim.org/1.0/openrobotics/models/oven/1 |
| `assets/fuel_17` | https://fuel.gazebosim.org/1.0/openrobotics/models/refrigerator/1 |
| `assets/fuel_18` | https://fuel.gazebosim.org/1.0/openrobotics/models/sofa/3 |
| `assets/fuel_19` | https://fuel.gazebosim.org/1.0/openrobotics/models/squareshelf/3 |
| `assets/fuel_20` | https://fuel.gazebosim.org/1.0/openrobotics/models/toilet/2 |
| `assets/fuel_21` | https://fuel.gazebosim.org/1.0/openrobotics/models/tvstand/2 |
| `assets/fuel_22` | Local compatibility copy of Table v4; see original scene package provenance. |

The program uses the Ultralytics framework and a trained model; Ultralytics YOLO26 is offered under AGPL-3.0 and Enterprise terms: https://docs.ultralytics.com/models/yolo26/ . Rights in project code and custom training data/checkpoint remain to be confirmed with their owners. The listed URLs identify upstream sources. The validated scene also contains local compatibility changes. Installing random Fuel releases cannot reproduce its checksum manifest.

## Files to request from the team

| Resource | Obtain from | Verified identification |
|---|---|---|
| Entire `Ma_EnvGen_52People_20261115/` | The Environment Generation teammate who prepared the MA52 handoff. Request the original directory including its `checksums.json`, assets, scene, source, scripts and provenance. | Manifest SHA-256 `ebcc021bf3ab383ce8908ccf2bea790215a710566e263c71894cf01814aebc6d`, world template SHA-256 `45cf09705b165ffbd2c4fabf21e9ff70fa38fdd8aa28203aaa44fc94b1d74c5e`, 434 manifest entries. |
| `model_weights/best_optimized.pt` | The vision or Mission Planner maintainer via the team's authorized project handoff. Ask for this exact first optimized checkpoint. The original `linux_handoff/weights/best.pt` has a different digest. | SHA-256 `bab589d77e071c0ae12cc046b619849f9b6cd02db8c9e6d92566dba3ab5fa30d` |
| Working UAV model | Reproduced from the authorized MA52 `scene/drone.sdf` using `handoff/tools/horizontal_camera.patch`. | Input SHA-256 `27cb00186365c987c0bf45b3ceb860b90ca3a8e5fbf6d9e8d5d4713de3f4c781`; resulting working model SHA-256 `f4c8b374b66ea6b2d2ec5c8f2d2122302cd0e8bb3283a0e48ecadab931d390df`. |
| Historical migration test fixtures (optional) | The Mission Planner maintainer's original assignment archive. Request files at the exact paths in `handoff/legacy_regression_files.json`. The 38 historical image files are needed only for the migration integrity test. | The manifest lists the SHA-256 of every input. Frame and session files are never taken from another run or regenerated to satisfy this test. |

The two runtime inputs are available separately from authorized team owners. There is no verified public download for the assembled MA52 directory or fine-tuned weight. The installer checks every scene member and model digest before use. Preserve the scene's original metadata and licensing information for local use.
