# Computer Vision

The shipped checkpoint is the project's single-class **YOLO26n** detector, `weights/best_optimized.pt`. Class `0` is `game_figure`. The production log from 20 November 2026 recorded this exact SHA-256 and a ready model at confidence 0.25 and input size 640. The original `best.pt` and later experimental weights are different checkpoints. See [the model configuration](config/model.json).

## Install on Ubuntu 24.04

Use Python 3.12. For the ROS integration, use the system interpreter and a virtual environment with system packages so Jazzy's `rclpy` remains available. Install `python3-venv` and `fonts-dejavu-core` for environment creation and preview text. ROS integration also requires Jazzy `rclpy`, `sensor_msgs` and `std_msgs`.

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu118
.venv/bin/python -m pip install -r requirements.txt
```

This is the tested Torch/CUDA combination on an NVIDIA RTX 3070 Laptop GPU. Use a driver supported by the chosen PyTorch wheel. For CPU-only installation replace `cu118` in the index URL with `cpu` and pass `--device cpu`. The machine may need online package installation. The camera node chooses CUDA device 0 when available, otherwise CPU. Verify the weight before loading it.

```bash
sha256sum -c SHA256SUMS.txt
CV_PYTHON=.venv/bin/python bash test_cv.sh --preview-dir /tmp/ma52-cv-previews
```

The test uses one recorded Gazebo positive and a synthetic blank negative. It checks the installed detector, independent of ROS. For your images, run `.venv/bin/python image_inference.py /path/to/image.png`.

## Python API

Run from this directory or add it to the Python module search path.

```python
from PIL import Image
from detector import FigureDetector

with FigureDetector() as detector:
    print(detector.metadata)
    with Image.open("examples/positive.png") as image:
        result = detector.predict(image, drone_id="drone_0")
```

The API accepts Pillow images and unsigned 8-bit `H×W×3` RGB arrays. Convert OpenCV BGR arrays to RGB before passing them. The extracted production worker performs the RGB-to-BGR conversion for Ultralytics, which handles model resize and letterboxing. Each detection contains class ID, class name, confidence and `x1,y1,x2,y2` in the **original image's pixels**, measured from the top left. Frame-level fields carry source ID, original stamp in nanoseconds and camera frame. Standalone fields default to JSON null where no metadata is supplied.

## ROS 2 example

```bash
source /opt/ros/jazzy/setup.bash
.venv/bin/python ros_camera.py --camera drone_0 /drone_0/image /drone_0/detections
```

Repeat `--camera DRONE_ID IMAGE_TOPIC OUTPUT_TOPIC` for additional cameras. The default input/output are those shown above. Inputs use `sensor_msgs/msg/Image` with volatile best-effort QoS, one latest sample per camera. Supported encodings are `rgb8`, `bgr8`, `rgba8` and `bgra8`. Outputs are volatile, reliable `std_msgs/msg/String` JSON messages at QoS depth 10. Each emitted record has schema version 1, the input's unmodified header frame and simulation/ROS timestamp, image dimensions, and boxes, including an empty list when the inference yields zero detections. The ROS node and worker run locally with no keyboard, Planner or PyQt dependency. The contract is documented in the combined package's integration guide.

Treat confidence as the model's score. The 2D output requires separate camera calibration, TF and localization to obtain 3D coordinates.

## Checkpoint and sample provenance

The checkpoint was fine-tuned by the project team with the Ultralytics framework. Preserve the model hash and confirm redistribution rights with the maintainers before sharing beyond the authorized team. Ultralytics documents its [YOLO26 license options](https://docs.ultralytics.com/models/yolo26/). The positive input is a time-matched camera frame captured on drone_2 at the MA52 spawn and shows a modelled figure. The negative is a synthetic black RGB frame for smoke testing. This pair supports installation validation, with separate data required for performance evaluation.
