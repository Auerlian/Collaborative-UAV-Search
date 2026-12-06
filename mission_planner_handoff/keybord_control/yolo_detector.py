"""Latest-frame YOLO worker. No ROS publishers or flight-control dependencies."""

from __future__ import annotations

from collections import deque
from contextlib import redirect_stdout
import hashlib
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import threading
import time
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WEIGHTS = ROOT / "model_weights/best_optimized.pt"
# Fine-tuned on the chameleon search target in generated worlds (train_target_detector.py at the repo root).
CHAMELEON_WEIGHTS = ROOT / "model_weights/chameleon_best.pt"
DEFAULT_PYTHON = ROOT / ".venv-yolo/bin/python"
INFERENCE_THREADS = 2


def worker_environment(base: dict[str, str]) -> dict[str, str]:
    """Environment for the inference worker: native thread pools capped at INFERENCE_THREADS.

    torch.set_num_threads(2) alone left OpenMP/OpenCV pools of one thread per core spinning in the
    worker (ThinkBook i7-1165G7, 2026-11-23: ~560% CPU), which starved Gazebo and the flight
    supervisor so badly that T arrived 37 s late and was rejected as focused_input_not_fresh.
    Values the user already set are kept.
    """
    env = dict(base)
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env.setdefault(name, str(INFERENCE_THREADS))
    env.setdefault("OMP_WAIT_POLICY", "PASSIVE")
    return env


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


class LatestFrameDetector:
    """One in-flight image plus one replaceable pending image; GUI never waits."""

    def __init__(self, weights: Path, conf: float, imgsz: int, device: str, fps: float) -> None:
        self.config = {"weights": str(weights.expanduser().resolve()), "conf": conf,
                       "imgsz": imgsz, "device": device, "max_fps": fps}
        self.lock = threading.Condition()
        self.pending: tuple[int, Any] | None = None
        self.latest: tuple[Any, dict[str, Any]] | None = None
        self.generation = 0
        self.dropped = 0
        self.completed = 0
        self.arrivals: deque[float] = deque(maxlen=100)
        self.latencies: deque[float] = deque(maxlen=100)
        self.status = "LOADING"
        self.error: str | None = None
        self.info: dict[str, Any] = {}
        self.stopping = False
        self.process: subprocess.Popen | None = None
        self.thread = threading.Thread(target=self._run, name="yolo-latest-frame", daemon=True)
        self.thread.start()

    def submit(self, frame: Any) -> None:
        with self.lock:
            if self.stopping or self.error:
                return
            if self.pending is not None:
                self.dropped += 1
            self.pending = (self.generation, frame)
            self.lock.notify()

    def reset(self) -> None:
        with self.lock:
            self.generation += 1
            self.pending = None
            self.latest = None

    def snapshot(self) -> tuple[Any, dict[str, Any]] | None:
        with self.lock:
            return self.latest if not self.error else None

    def metadata(self) -> dict[str, Any]:
        with self.lock:
            return {**self.config, **self.info, "status": self.status, "error": self.error}

    def metrics(self) -> dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            recent = [t for t in self.arrivals if now - t <= 3.0]
            fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 else 0.0
            return {"status": self.status, "detection_fps": fps,
                    "inference_latency_ms_mean": sum(self.latencies) / len(self.latencies) if self.latencies else None,
                    "latest_result_frame_age_s": now - self.latest[0].received_monotonic if self.latest else None,
                    "completed_frames": self.completed, "dropped_pending_frames": self.dropped,
                    "pending_frames": int(self.pending is not None), "error": self.error}

    def _response(self, timeout: float) -> dict[str, Any]:
        deadline = time.monotonic() + timeout
        assert self.process is not None and self.process.stdout is not None
        while not self.stopping and time.monotonic() < deadline:
            if select.select([self.process.stdout], [], [], 0.1)[0]:
                line = self.process.stdout.readline()
                if not line:
                    raise RuntimeError(f"Inference process exited (code={self.process.poll()})")
                response = json.loads(line)
                if response.get("error"):
                    raise RuntimeError(response["error"])
                return response
        raise RuntimeError("Inference process stopped or timed out")

    def _run(self) -> None:
        try:
            weights = Path(self.config["weights"])
            if not weights.is_file():
                raise FileNotFoundError(f"Model weights not found: {weights}")
            if not DEFAULT_PYTHON.is_file():
                raise FileNotFoundError(f"Project inference environment not found: {DEFAULT_PYTHON}. See the installation instructions.")
            digest = hashlib.sha256(weights.read_bytes()).hexdigest()
            with self.lock:
                self.info["weights_sha256"] = digest
            env = worker_environment(os.environ)
            env["YOLO_CONFIG_DIR"] = str(ROOT / ".venv-yolo/ultralytics_config")
            self.process = subprocess.Popen(
                [str(DEFAULT_PYTHON), "-m", "keybord_control.yolo_detector", "--worker", json.dumps(self.config)],
                cwd=ROOT, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=None, bufsize=0, start_new_session=True,
            )
            ready = self._response(120.0)
            with self.lock:
                self.info.update(ready)
                self.status = "READY"
            print("[YOLO] " + json.dumps(self.metadata(), ensure_ascii=False), flush=True)
            next_allowed = 0.0
            while not self.stopping:
                with self.lock:
                    while not self.stopping and (self.pending is None or time.monotonic() < next_allowed):
                        self.lock.wait(timeout=max(0.01, min(0.1, next_allowed - time.monotonic())))
                    if self.stopping:
                        break
                    generation, frame = self.pending
                    self.pending = None
                started = time.monotonic()
                pixels = frame.image.convert("RGB").tobytes()
                header = json.dumps({"width": frame.width, "height": frame.height,
                                     "stamp_ns": frame.stamp_ns, "bytes": len(pixels)}).encode()
                assert self.process.stdin is not None
                payload = memoryview(struct.pack("!I", len(header)) + header + pixels)
                while payload:
                    written = self.process.stdin.write(payload)
                    if not written:
                        raise RuntimeError("Inference process input pipe closed")
                    payload = payload[written:]
                self.process.stdin.flush()
                result = self._response(20.0)
                if result["image_timestamp_ns"] != frame.stamp_ns:
                    raise RuntimeError("Inference timestamp mismatch. Overlay discarded.")
                result["received_to_result_ms"] = (time.monotonic() - frame.received_monotonic) * 1000
                with self.lock:
                    if generation == self.generation:
                        self.latest = (frame, result)
                        self.completed += 1
                        self.arrivals.append(time.monotonic())
                        self.latencies.append(result["inference_latency_ms"])
                next_allowed = started + 1.0 / self.config["max_fps"]
        except Exception as exc:
            if not self.stopping:
                with self.lock:
                    self.status, self.error, self.latest = "DETECTION ERROR", str(exc), None
                print(f"[YOLO] DETECTION ERROR: {exc}", file=sys.stderr, flush=True)
        finally:
            self._stop_process()

    def _stop_process(self) -> None:
        process = self.process
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)

    def close(self) -> None:
        with self.lock:
            self.stopping = True
            self.lock.notify_all()
        self._stop_process()
        self.thread.join(timeout=4)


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
        torch.set_num_threads(INFERENCE_THREADS)
        try:
            import cv2
            cv2.setNumThreads(1)  # OpenCV's own pool would otherwise take every core
        except ImportError:
            pass
        device = config["device"]
        if device == "auto":
            device = "0" if torch.cuda.is_available() else "cpu"
        if device != "cpu" and not torch.cuda.is_available():
            raise RuntimeError("CUDA was requested but is unavailable in PyTorch. Use --device cpu for CPU inference.")
        model = YOLO(config["weights"])
        names = {int(k): str(v) for k, v in model.names.items()}
        if model.task != "detect" or len(names) != 1 or 0 not in names:
            raise RuntimeError(f"Expected a single-class detection checkpoint with class id 0. Loaded task={model.task}, classes={names}")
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
