# MA52 and detector provenance

These local export files contain the actual installed MA52 runtime assets and custom checkpoint for the project's internal team handoff. Keep this copy under the team's authorized access. Obtain clearance from the project owners before sharing assets beyond the team. Preserve each included model.config and upstream credit file. Verify the individual license terms when redistributing any asset. The scene is derived from EnvironmentGeneration commit `6c13d0c1f1f53463068ac5b937d11214b183bcb9` with the later 52-figure placement. The export uses the verified horizontal camera SDF from the working project.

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


A compatibility port of the upstream Fuel asset is frozen inside each package folder. For individually authorized Fuel downloads, open the version-pinned URL above or run `gz fuel download -u '<exact URL from table>'` and then have the environment maintainer provide the matching compatibility changes. In particular, ask the environment maintainer for the bundled Table v4 variant and the project-authored world, figure models and textures. Ask the vision maintainer for the exact `best_optimized.pt` if you receive a source-only checkout. The authors' assembled world and fine-tuned checkpoint have no verified public download. `SHA256SUMS.txt` and `MA52_Environment/checksums.json` identify the exact bytes to request.

The positive smoke test and validation images are frames from the project's simulator. The negative smoke test is synthetic. The positive images have the same team-use boundary as the scene they depict. This package grants no new redistribution rights.
