"""Standalone entry point for the project's existing YOLO inference worker."""
import hashlib
import json
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads((ROOT / "config/model.json").read_text())


class FigureDetector:
    """Persistent single-request detector. Call predict from one thread at a time."""

    def __init__(self, weights_path=None, *, confidence=None, imgsz=None, device=None):
        self.weights = Path(weights_path or ROOT / CONFIG["weights"]).resolve()
        with self.weights.open("rb") as content:
            digest = hashlib.file_digest(content, "sha256").hexdigest()
        if digest != CONFIG["sha256"]:
            raise ValueError(f"Checkpoint SHA-256 mismatch: {self.weights}. Check for an incomplete LFS download.")
        settings = dict(weights=str(self.weights), conf=CONFIG["confidence"] if confidence is None else confidence,
                        imgsz=imgsz or CONFIG["imgsz"], device=device or CONFIG["device"])
        self.worker = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name("yolo_worker.py")), "--worker", json.dumps(settings)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, env=os.environ.copy(),
        )
        try:
            self.metadata = {**settings, **self._receive(120), "weights_sha256": digest}
        except BaseException:
            self.close()
            raise

    def _receive(self, timeout):
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.worker.stdout], [], [], remaining)[0]:
                raise TimeoutError("Detector worker timed out.")
            part = os.read(self.worker.stdout.fileno(), 65536)
            if not part:
                raise RuntimeError("Detector worker stopped before returning a result.")
            buffer.extend(part)
            if b"\n" in part:
                result = json.loads(buffer)
                if "error" in result:
                    raise RuntimeError(result["error"])
                return result

    def predict(self, image, *, image_timestamp_ns=None, drone_id=None, camera_frame=None):
        """Accept a Pillow image or an H×W×3 uint8 RGB array."""
        if not isinstance(image, Image.Image):
            if str(image.dtype) != "uint8" or image.ndim != 3 or image.shape[2] != 3:
                raise ValueError("Expected an H×W×3 uint8 RGB array.")
            image = Image.fromarray(image)
        image = image.convert("RGB")
        raw = image.tobytes()
        header = json.dumps(dict(width=image.width, height=image.height, stamp_ns=image_timestamp_ns,
                                 bytes=len(raw))).encode()
        message = memoryview(struct.pack("!I", len(header)) + header + raw)
        while message:
            count = self.worker.stdin.write(message)
            if not count:
                raise RuntimeError("Detector worker input closed.")
            message = message[count:]
        result = self._receive(30)
        if result["image_timestamp_ns"] != image_timestamp_ns:
            raise RuntimeError("Detector response stamp mismatch.")
        result.update(drone_id=drone_id, camera_frame=camera_frame, bbox_format="xyxy")
        return result

    def close(self):
        if self.worker.poll() is None:
            try:
                self.worker.terminate()
                self.worker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.worker.kill()
                self.worker.wait()
        self.worker.stdin.close()
        self.worker.stdout.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
