# Ma furniture labels and persistent instance IDs

This development annotation set connects repeated camera views of the same furniture to the generated scene's unique instance names. LabelMe `label` keeps the 18-class taxonomy; numeric `group_id` identifies one physical furniture instance across images. The registry covers all 40 scene instances, while this collection labels 26 of them.

## Contents and results

- 105 raw 320 × 240 Gazebo RGB images, about 2.1 MB total PNG size.
- 105 LabelMe JSON files; 100 contain 121 boxes; 5 contain no boxes.
- 121 non-null numeric instance IDs, matched to the scene registry.
- 54 boxes from manual captures associated by route history and reviewed scene layout; 67 associated using automatic capture context and visual review.
- Two class corrections: `armchair` → `dining_chair` in `drone_0_image_4000_800000000_728b5f.png`; `bathtub` → `kitchen_sink` in `drone_0_image_12334_000000000_05e9ad.png`.
- Original box coordinates and image review flags retained. Two existing duplicate-box groups are documented, not silently deleted.

`images/` holds original PNGs and their paired LabelMe JSONs. `metadata/` preserves source ROS topic, frame and image acquisition timestamps. Automatic captures also retain simulated camera viewpoint/target context. The viewpoint target is not automatically the identity of every box in an image.

`instance_registry.csv` maps numeric IDs to readable names such as bed1 and exact scene names such as `room_2_bed_0`. IDs are unique across the scene: bedside_table1 therefore has ID 7, not ID 1. `shape_identity_audit.csv` documents each association and its evidence. `identity_report.html` provides a readable report. `scene_provenance.json` keeps the source scene hash. Positions in the registry are simulator world truth, not SLAM map output or image-derived object positions.

## Review and validation

Open this directory's `images/` folder in LabelMe. Double-click a box label to inspect Group ID. Preserve the class list order and stable instance IDs. Run the bundled validator with Python 3:

```bash
python3 vision/furniture/examples/pilot652_instance_labels_20261112/verify.py
```

The validator checks package integrity, class/ID consistency, image/annotation pairing and box structure. It does not certify visual completeness. See `quality_notes.json`: some background furniture needs annotation, empty images need review before negative-sample use, partial framing exists, and 2 duplicate groups need cleanup. No training-ready YOLO export or accuracy metrics are claimed. Keep all views of this scene in one evaluation split.

## 来源与今天完成的工作

本次整合保存照片、人工框、统一实例编号、两处类别纠正及逐框核对记录。105 张照片来自同一个 seed-652 场景；并非 105 件家具。40 件家具的编号表包含尚未拍摄的物品，目前已有框覆盖其中 26 件。类别名称不改为 bed1/bed2，实例身份放在 Group ID 中。

旧手动照片没有逐帧定位，身份是依据原飞行路线、拍摄顺序及画面布局推断；请保留这个推断性质。原图、原标注的虚拟机备份不随本成果目录上传。标注仍需去重、补漏，不能将审核勾选当作训练质量认证。

## Attribution

Furniture models: OpenRobotics Gazebo Fuel, with pinned versions and CC-BY 4.0 / CC0 notes in the project's `furniture_catalogue.py`. Capture source: the Collaborative-UAV-Search simulation and Ma's camera/annotation workflow. Manual curation: Ruixin Ma; instance reconciliation and packaging assisted by Codex. This package does not redistribute pretrained model weights or Python environments.

## Latest user revision

Preserved the user deletion of one overlapping dining-chair rectangle in `drone_0_image_4000_800000000_728b5f.png`. The current delivery contains 121 boxes and two remaining duplicate-bed groups. The earlier 122-box update receipt describes the preceding revision, not this delivery.
