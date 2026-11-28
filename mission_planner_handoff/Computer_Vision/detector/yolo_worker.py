"""Inference worker extracted from keybord_control/yolo_detector.py."""

from contextlib import redirect_stdout
import json
import math
import struct
import sys
import time
from typing import Any


def draw_detections(image: Any, result: dict[str, Any]) -> Any:
    """Draw only on a detached preview at original camera pixel coordinates."""
    from PIL import ImageDraw, ImageFont
    preview = image.convert("RGB").copy()
    draw = ImageDraw.Draw(preview)
    font = ImageFont.truetype("DejaVuSans.ttf", 12)
    for box in result["detections"]:
        xyxy = [box[k] for k in ("x1", "y1", "x2", "y2")]
        draw.rectangle(xyxy, outline=(0, 220, 255), width=2)
        label = f"{box['class_name']} {box['confidence']:.2f}"
        x, y = max(0, min(xyxy[0], preview.width - 150)), max(0, xyxy[1] - 17)
        draw.rectangle((x, y, x + draw.textlength(label, font=font) + 4, y + 17), fill=(0, 35, 45))
        draw.text((x + 2, y), label, fill=(255, 255, 255), font=font)
    return preview


def _read_exact(stream: Any, size: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < size:
        part = stream.read(size - len(chunks))
        if not part:
            raise EOFError
        chunks.extend(part)
    return bytes(chunks)


def worker(config: dict[str, Any]) -> None:
    """Official YOLO inference; numpy input is explicitly converted RGB -> BGR."""
    with redirect_stdout(sys.stderr):
        import numpy as np
        import torch
        import ultralytics
        from ultralytics import YOLO
        torch.set_num_threads(2)
        device = config["device"]
        if device == "auto":
            device = "0" if torch.cuda.is_available() else "cpu"
        if device != "cpu" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but is unavailable in PyTorch. Use --device cpu for CPU inference.")
        model = YOLO(config["weights"])
        names = {int(k): str(v) for k, v in model.names.items()}
        if model.task != "detect" or names != {0: "game_figure"}:
            raise RuntimeError(f"Expected single-class detection weights for 0: game_figure. Loaded task={model.task}, classes={names}")
        options = dict(imgsz=config["imgsz"], conf=config["conf"], device=device, verbose=False, save=False)
        model.predict(np.zeros((480, 640, 3), dtype=np.uint8), **options)
        if device != "cpu":
            torch.cuda.synchronize()
    print(json.dumps({"class_names": names, "task": model.task, "ultralytics": ultralytics.__version__,
                      "torch": torch.__version__, "torch_cuda": torch.version.cuda,
                      "device": device, "gpu": torch.cuda.get_device_name(int(device)) if device != "cpu" else None,
                      "architecture": type(model.model).__name__}), flush=True)
    while True:
        try:
            size = struct.unpack("!I", _read_exact(sys.stdin.buffer, 4))[0]
            header = json.loads(_read_exact(sys.stdin.buffer, size))
            raw = _read_exact(sys.stdin.buffer, header["bytes"])
        except EOFError:
            break
        width, height = header["width"], header["height"]
        rgb = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 3)
        started = time.monotonic()
        with redirect_stdout(sys.stderr):
            result = model.predict(rgb[:, :, ::-1].copy(), **options)[0]
            if device != "cpu":
                torch.cuda.synchronize()
        elapsed_ms = (time.monotonic() - started) * 1000
        detections = []
        for xyxy, confidence, cls in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist(), result.boxes.cls.tolist()):
            x1, y1, x2, y2 = xyxy
            if not all(math.isfinite(v) for v in (*xyxy, confidence)) or not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
                raise RuntimeError(f"Invalid detector bounding box:{xyxy}")
            detections.append({"class_id": int(cls), "class_name": names[int(cls)],
                               "confidence": confidence, "x1": x1, "y1": y1, "x2": x2, "y2": y2,
                               "image_timestamp_ns": header["stamp_ns"]})
        print(json.dumps({"image_timestamp_ns": header["stamp_ns"], "width": width, "height": height,
                          "inference_latency_ms": elapsed_ms, "detections": detections,
                          "status": "COMPLETE", "coordinate_system": "original_image_pixels"}), flush=True)


if __name__ == "__main__":
    try:
        worker(json.loads(sys.argv[2]))
    except Exception as exc:
        print(json.dumps({"error": f"{type(exc).__name__}: {exc}"}), flush=True)
        raise SystemExit(1)
