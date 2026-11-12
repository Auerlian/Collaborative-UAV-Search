# Ma supplementary furniture labels (scene 652)

This delivery adds the 14 previously missing furniture instances, including the toilet2 demonstration, to the existing Ma furniture work. It contains 41 selected RGB images, 41 paired LabelMe JSON files and 66 rectangles from the latest saved annotations. 41 images currently have `human_reviewed` checked. Existing datasets remain in their original directories.

## Contents and identity rules

- `images/`: original 320x240 PNGs and matching editable LabelMe JSON files.
- `metadata/`: camera topic, source timestamp and simulator capture pose.
- `instance_registry.json` / `.csv`: the existing 40-instance identity registry.
- `identity_report.html`: readable names, categories, Group IDs and per-image correspondence.
- `shape_identity_audit.csv`: one record per rectangle.
- `summary.json`: selected filenames, counts, review flags and view exceptions.
- `verify.py` / `manifest.json`: validation and file integrity checks.

Classes remain `bed`, `bedside_table`, etc. Group IDs are globally unique and unchanged across different photos of the same scene instance. They were assigned in the earlier Ma registry, ordered by furniture category and room; they are not automatically generated Gazebo IDs. World positions come from the fixed simulation scene and capture context, not visual localisation.

## Coverage and review limits

13 instances have front, left-oblique and right-oblique views. `room_7_bedsidetable_1` (`bedside_table7`, Group ID 13) has front and right-oblique only: wall clearance prevents the left view. Side angles can be shallower where walls restrict camera positions. Discarded framing trials are excluded.

The only image review flag is `human_reviewed`; current saved values are preserved. Small or cropped background furniture is included when identifiable. Check those boxes before training; this package has no train/validation/test split or trained model. The older dataset's duplicate/omission warnings are not resolved by this supplement.

## 中文说明

本目录是新增补拍数据：14件家具（包含最初马桶示例）、41张选定原图、41个同名标注、66个框。读取虚拟机里最新保存的标注，保留用户修改。只使用human_reviewed，已勾选41张。Group ID沿用此前登记表；床头柜7（ID13）受墙面净空限制缺左斜侧面，其余13件各三个角度。小型、截断的背景框仍需复核。

验证：`python3 verify.py`

LabelMe：Open Dir选择本目录的images文件夹；D下一张、A上一张、Ctrl+S保存。人工检查后再勾选human_reviewed。
