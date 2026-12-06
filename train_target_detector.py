#!/usr/bin/env python3
"""Fine-tune the YOLO checkpoint on the search-target (chameleon) dataset from capture_dataset.py targets.

The dataset comes straight from the capture, which already writes YOLO labels, train/val/test splits and
dataset.yaml (class 0: target), so no reorganising is needed:

  python3 capture_dataset.py targets --total 500 --render-engine ogre        on the Ubuntu VM, needs Gazebo
  python3 train_target_detector.py --data dataset/targets/dataset.yaml       anywhere with ultralytics

Check a dataset without training (needs only PyYAML):
  python3 train_target_detector.py --data dataset/targets/dataset.yaml --check

Training starts from mission_planner_handoff/model_weights/best_optimized.pt (Ma's game_figure detector) by
default; --base yolov8n.pt or another checkpoint also works. The device is picked in the order CUDA, Apple MPS,
CPU. The run goes to mission_runs/training/<name>/ with Ultralytics' own outputs, and report.json there records
the dataset, settings, val and test metrics and the new checkpoint's SHA-256. The script ends by printing how to
pin and install the checkpoint as mission_planner_handoff/model_weights/chameleon_best.pt.

A stopped run carries on with --resume mission_runs/training/<name>/weights/last.pt.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parent
PLANNER = ROOT / 'mission_planner_handoff'
DEFAULT_BASE = PLANNER / 'model_weights' / 'best_optimized.pt'
DEFAULT_PROJECT = ROOT / 'mission_runs' / 'training'
INSTALLED_NAME = 'chameleon_best.pt'
CLASS_NAMES = {0: 'target'}
SPLITS = ('train', 'val', 'test')
IMAGE_SUFFIXES = {'.png', '.jpg', '.jpeg', '.bmp'}


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def read_yaml(path):
    """PyYAML if present; otherwise the flat layout capture_dataset.py writes (key: value, and a names: block)."""
    text = path.read_text(encoding='utf-8')
    try:
        import yaml
        return yaml.safe_load(text) or {}
    except ModuleNotFoundError:
        pass
    spec, block = {}, None
    for raw in text.splitlines():
        line = raw.split('#', 1)[0].rstrip()
        if not line.strip():
            continue
        key, _, value = line.strip().partition(':')
        value = value.strip().strip('\'"')
        if raw[0] in ' \t' and block is not None:
            spec[block][key.strip('\'"')] = value
        elif value:
            spec[key], block = value, None
        else:
            spec[key], block = {}, key
    return spec


def check_split(images, labels):
    """Count images, positives and boxes in one split, and list label problems."""
    counts = {'images': 0, 'positives': 0, 'negatives': 0, 'boxes': 0, 'missing_labels': 0}
    problems = []
    if not images.is_dir():
        return counts, problems
    for image in sorted(p for p in images.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES):
        counts['images'] += 1
        label = labels / (image.stem + '.txt')
        if not label.is_file():
            # The capture writes an empty file for a negative, so a missing one means a broken copy.
            counts['missing_labels'] += 1
            continue
        lines = [line.split() for line in label.read_text(encoding='utf-8').splitlines() if line.strip()]
        for n, fields in enumerate(lines, 1):
            try:
                ok = len(fields) == 5 and int(fields[0]) in CLASS_NAMES and all(0 <= float(v) <= 1 for v in fields[1:])
            except ValueError:
                ok = False
            if not ok and len(problems) < 10:
                problems.append(f'{label.name}:{n}: expected "0 x y w h" with values 0 to 1, got "{" ".join(fields)}"')
        counts['boxes'] += len(lines)
        counts['positives' if lines else 'negatives'] += 1
    return counts, problems


def check_dataset(data):
    """Read dataset.yaml as Ultralytics will and check every split. Exits on anything that would spoil training."""
    if not data.is_file():
        sys.exit(f'No dataset.yaml at {data}. Capture one with: python3 capture_dataset.py targets --total 500')
    spec = read_yaml(data)
    base = Path(spec.get('path') or data.parent)
    if not base.is_absolute():
        base = (data.parent / base).resolve()
    names = spec.get('names')
    names = dict(enumerate(names)) if isinstance(names, list) else {int(k): str(v) for k, v in (names or {}).items()}
    errors = []
    if names != CLASS_NAMES:
        errors.append(f'dataset.yaml names should be {CLASS_NAMES}, found {names}')
    summary = {}
    for split in SPLITS:
        if not spec.get(split):
            continue
        images = base / spec[split]
        if images.parent.name != 'images':
            # Ultralytics finds labels by swapping images/ for labels/, as the capture lays them out.
            errors.append(f'{split}: expected an images/<split> folder, got {images}')
            continue
        labels = images.parent.parent / 'labels' / images.name
        counts, problems = check_split(images, labels)
        summary[split] = counts
        errors += [f'{split}: {p}' for p in problems]
        if counts['missing_labels']:
            errors.append(f'{split}: {counts["missing_labels"]} image(s) have no label file in {labels}')
    for split in ('train', 'val'):
        if not summary.get(split, {}).get('positives'):
            errors.append(f'{split}: no images with a labelled target')
    return summary, errors


def pick_device(requested):
    import torch
    if requested != 'auto':
        return requested
    if torch.cuda.is_available():
        return '0'
    if getattr(torch.backends, 'mps', None) and torch.backends.mps.is_available():
        return 'mps'
    return 'cpu'


def metrics(result):
    box = result.box
    return {'precision': round(float(box.mp), 4), 'recall': round(float(box.mr), 4),
            'mAP50': round(float(box.map50), 4), 'mAP50_95': round(float(box.map), 4)}


def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--data', type=Path, default=ROOT / 'dataset' / 'targets' / 'dataset.yaml',
                        help='dataset.yaml written by capture_dataset.py targets (default: %(default)s)')
    parser.add_argument('--check', action='store_true', help='check the dataset and stop')
    parser.add_argument('--base', default=str(DEFAULT_BASE),
                        help='checkpoint to fine-tune, or an Ultralytics name such as yolov8n.pt (default: best_optimized.pt)')
    parser.add_argument('--resume', type=Path, metavar='LAST_PT', help='carry on a stopped run from its weights/last.pt')
    parser.add_argument('--epochs', type=int, default=50)
    parser.add_argument('--patience', type=int, default=10, help='stop after this many epochs without improvement')
    parser.add_argument('--imgsz', type=int, default=640,
                        help='training size; the planner predicts at 640 by default (default: %(default)s)')
    parser.add_argument('--batch', type=int, default=16, help='images per batch; lower it if memory runs out')
    parser.add_argument('--device', default='auto', help='auto, cpu, mps or a CUDA index such as 0 (default: auto)')
    parser.add_argument('--workers', type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument('--project', type=Path, default=DEFAULT_PROJECT, help='folder for runs (default: %(default)s)')
    parser.add_argument('--name', default='chameleon_v1', help='run name (default: %(default)s)')
    parser.add_argument('--seed', type=int, default=0)
    return parser.parse_args()


def main():
    args = parse_arguments()
    data = args.data.resolve()
    summary, errors = check_dataset(data)
    for split, counts in summary.items():
        print(f'{split:>5}: {counts["images"]} images, {counts["positives"]} with targets ({counts["boxes"]} boxes), '
              f'{counts["negatives"]} negatives', flush=True)
    if errors:
        print('Dataset problems:', *errors, sep='\n  ', file=sys.stderr)
        sys.exit(1)
    if args.check:
        print(f'Dataset OK: {data}')
        return

    try:
        import torch
        import ultralytics
        from ultralytics import YOLO
    except ModuleNotFoundError as exc:
        sys.exit(f'Missing {exc.name}. Install with: pip install ultralytics (or use mission_planner_handoff/.venv-yolo)')
    base = Path(args.base)
    if not args.resume and base.suffix == '.pt' and (base.is_absolute() or base.parent != Path('.')) and not base.is_file():
        sys.exit(f'No base checkpoint at {base}. Provision it with mission_planner_handoff/handoff/tools/provision.py '
                 '--weights, or pass --base yolov8n.pt to start from the public COCO weights.')
    device = pick_device(args.device)
    print(f'Device: {device}  ultralytics {ultralytics.__version__}  torch {torch.__version__}', flush=True)

    started = time.time()
    if args.resume:
        model = YOLO(str(args.resume))
        model.train(resume=True)
    else:
        model = YOLO(str(base))
        model.train(data=str(data), epochs=args.epochs, patience=args.patience, imgsz=args.imgsz, batch=args.batch,
                    device=device, workers=args.workers, project=str(args.project.resolve()), name=args.name,
                    exist_ok=False, seed=args.seed, deterministic=True)
    save_dir = Path(model.trainer.save_dir)
    best = save_dir / 'weights' / 'best.pt'
    trained_s = time.time() - started
    if not best.is_file():
        sys.exit(f'Training finished without {best}')

    trained = YOLO(str(best))
    names = {int(k): str(v) for k, v in trained.names.items()}
    if trained.task != 'detect' or names != CLASS_NAMES:
        sys.exit(f'{best} has task={trained.task} classes={names}; expected detect {CLASS_NAMES}')
    evaluation = {}
    for split in ('val', 'test'):
        if summary.get(split, {}).get('images'):
            result = trained.val(data=str(data), split=split, imgsz=args.imgsz, batch=args.batch, device=device,
                                 project=str(save_dir), name=f'eval_{split}', exist_ok=True, plots=True)
            evaluation[split] = metrics(result)

    digest = sha256(best)
    epochs_run = getattr(model.trainer, 'epoch', None)
    report = {
        'created_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
        'dataset': {'yaml': str(data), 'splits': summary},
        'base': {'path': str(base), 'sha256': sha256(base) if base.is_file() else None},
        'settings': {'epochs': args.epochs, 'epochs_run': epochs_run + 1 if isinstance(epochs_run, int) else None,
                     'patience': args.patience, 'imgsz': args.imgsz, 'batch': args.batch, 'seed': args.seed,
                     'resumed_from': str(args.resume) if args.resume else None},
        'environment': {'device': device, 'ultralytics': ultralytics.__version__, 'torch': torch.__version__,
                        'python': platform.python_version(), 'machine': f'{platform.system()} {platform.machine()}'},
        'training_seconds': round(trained_s),
        'metrics': evaluation,
        'checkpoint': {'path': str(best), 'sha256': digest, 'bytes': best.stat().st_size, 'classes': names},
    }
    (save_dir / 'report.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')

    print(f'\nTrained in {trained_s / 60:.0f} min. Report: {save_dir / "report.json"}')
    for split, m in evaluation.items():
        print(f'  {split}: precision {m["precision"]:.3f}  recall {m["recall"]:.3f}  '
              f'mAP50 {m["mAP50"]:.3f}  mAP50-95 {m["mAP50_95"]:.3f}')
    print(f'\nCheckpoint {best}\nSHA-256    {digest}\n')
    print('To install it for the planner:')
    print(f"  1. In mission_planner_handoff/handoff/tools/provision.py set CHAMELEON_WEIGHT_SHA = '{digest}'")
    print(f'  2. cd mission_planner_handoff && python3 handoff/tools/provision.py --chameleon-weights {best}')
    print(f'     (installs model_weights/{INSTALLED_NAME}, which --scene generated uses by default)')
    if shutil.which('gz') is None:
        print('  Then copy the checkpoint and report to the Ubuntu VM if you trained elsewhere.')


if __name__ == '__main__':
    main()
