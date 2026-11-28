"""Run standalone inference and optionally save a labelled preview."""
import argparse
import json
from pathlib import Path

from PIL import Image

from detector import FigureDetector
from detector.yolo_worker import draw_detections


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", nargs="+", type=Path)
    parser.add_argument("--device", default="auto")
    parser.add_argument("--preview-dir", type=Path)
    parser.add_argument("--expect-count", type=int, action="append",
                        help="Repeat once per image to check the expected box count.")
    args = parser.parse_args()
    if args.expect_count is not None and len(args.expect_count) != len(args.images):
        parser.error("Supply one --expect-count per input image.")
    if args.preview_dir:
        args.preview_dir.mkdir(parents=True, exist_ok=True)
    failures = []
    with FigureDetector(device=args.device) as detector:
        for index, path in enumerate(args.images):
            with Image.open(path) as image:
                result = detector.predict(image)
                print(json.dumps(dict(image=str(path), **result)), flush=True)
                if args.preview_dir:
                    draw_detections(image, result).save(args.preview_dir / f"{path.stem}_detections.png")
                if args.expect_count is not None and len(result["detections"]) != args.expect_count[index]:
                    failures.append(f"{path}: expected {args.expect_count[index]} boxes, got {len(result['detections'])}")
    if failures:
        raise SystemExit("\n".join(failures))


if __name__ == "__main__":
    main()
