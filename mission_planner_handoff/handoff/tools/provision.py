#!/usr/bin/env python3
"""Install team-provided, digest-pinned resources beside a relocated checkout."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
SCENE = 'Ma_EnvGen_52People_20261115'
MANIFEST_SHA = 'ebcc021bf3ab383ce8908ccf2bea790215a710566e263c71894cf01814aebc6d'
WEIGHT_SHA = 'bab589d77e071c0ae12cc046b619849f9b6cd02db8c9e6d92566dba3ab5fa30d'
UAV_SHA = 'f4c8b374b66ea6b2d2ec5c8f2d2122302cd0e8bb3283a0e48ecadab931d390df'
# The chameleon (generated-world target) checkpoint from train_target_detector.py. Paste the SHA-256 that
# the training run prints once the checkpoint has been validated; until then --chameleon-weights refuses.
CHAMELEON_WEIGHT_SHA = '4a0d58fbd202e6d1be80aeaaa3500946cc960c702687f478227f209bafbb1f8e'


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def verify(path, expected):
    if path.is_symlink() or not path.is_file() or digest(path) != expected:
        raise ValueError(f'Missing or incorrect SHA-256: {path}')
    return path


def safe_source(folder, name):
    path = folder / name
    if Path(name).is_absolute() or '..' in Path(name).parts or path.resolve() != path:
        raise ValueError(f'Unsafe asset path: {name}')
    return path


def install_file(source, dest, expected):
    verify(source, expected)
    if dest.is_file() or dest.is_symlink():
        verify(dest, expected)
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent, prefix='.handoff-') as temp:
        staged = Path(temp) / 'file'
        shutil.copyfile(source, staged)
        verify(staged, expected)
        os.link(staged, dest)


def install_scene(source):
    source = source.resolve()
    target = ROOT / SCENE
    inventory = verify(source / 'checksums.json', MANIFEST_SHA)
    locked = json.loads(inventory.read_text())
    for name, sha in locked.items():
        verify(safe_source(source, name), sha)
    if target.exists():
        verify(target / 'checksums.json', MANIFEST_SHA)
        for name, sha in locked.items():
            verify(safe_source(target, name), sha)
    else:
        with tempfile.TemporaryDirectory(dir=ROOT, prefix='.handoff-scene-') as work:
            stage = Path(work) / SCENE
            for name, sha in dict(locked, **{'checksums.json': MANIFEST_SHA}).items():
                dest = stage / name
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(source / name, dest)
                verify(dest, sha)
            stage.rename(target)
    # Original published scene uses CRLF and lacks a final newline. The working
    # UAV file uses LF. Normalize only the temporary patch input.
    with tempfile.TemporaryDirectory() as work:
        base = Path(work) / 'uav.sdf'
        text = (target / 'scene/drone.sdf').read_text()
        base.write_text(text.rstrip('\n') + '\n')
        subprocess.run(['patch', '--batch', '--forward', str(base), str(HERE / 'horizontal_camera.patch')], check=True)
        install_file(base, ROOT / 'current_others/runtime_project/drone.sdf', UAV_SHA)
    print(f'MA52 verified: {len(locked)} scene files; horizontal UAV {UAV_SHA}.')


def install_fixtures(source):
    source = source.resolve()
    inventory = json.loads((HERE.parent / 'legacy_regression_files.json').read_text())
    for name, sha in inventory.items():
        verify(safe_source(source, name), sha)
    # Three pre-MA52 world fixtures historically embedded the author's checkout
    # in their target URI. Localize verified copies and their checksum sidecars;
    # historical source inputs retain their original hashes.
    with tempfile.TemporaryDirectory() as work:
        localized = {}
        for world in ('world', 'world_camera_test', 'world_camera_negative_test'):
            prefix = 'current_others/runtime_project/' + world
            sdf = (source / (prefix + '.sdf')).read_text()
            pattern = r'(?<=<uri>)/[^<\n]*/current_others/runtime_project/models/target/meccha_chameleon\.glb(?=</uri>)'
            mesh = ROOT / 'current_others/runtime_project/models/target/meccha_chameleon.glb'
            sdf, count = re.subn(pattern, lambda _: str(mesh), sdf)
            if count == 0:
                raise ValueError(f'Missing legacy mesh URI in {world}')
            derived = Path(work) / (world + '.sdf')
            derived.write_text(sdf)
            localized[prefix + '.sdf'] = derived
            side = json.loads((source / (prefix + '.json')).read_text())
            if 'world_sha256' in side:
                side['world_sha256'] = digest(derived)
                updated = Path(work) / (world + '.json')
                updated.write_text(json.dumps(side, indent=2) + '\n')
                localized[prefix + '.json'] = updated
        for name, sha in inventory.items():
            path = localized.get(name, source / name)
            dest = safe_source(ROOT, name)
            if dest.exists() and digest(dest) == sha:
                continue
            install_file(path, dest, digest(path) if name in localized else sha)
    print(f'Historical test fixtures verified: {len(inventory)} input files.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, help='Authorized MA52 package directory')
    parser.add_argument('--weights', type=Path, help='Authorized best_optimized.pt')
    parser.add_argument('--chameleon-weights', type=Path,
                        help='Validated chameleon checkpoint (best.pt from train_target_detector.py)')
    parser.add_argument('--regression-source', type=Path, help='Authorized historical assignment holding optional test inputs')
    args = parser.parse_args()
    if not any(vars(args).values()):
        parser.error('Supply --scene, --weights, --chameleon-weights, or --regression-source.')
    try:
        if args.scene:
            install_scene(args.scene)
        if args.weights:
            install_file(args.weights, ROOT / 'model_weights/best_optimized.pt', WEIGHT_SHA)
            print(f'YOLO checkpoint verified: {WEIGHT_SHA}.')
        if args.chameleon_weights:
            if not CHAMELEON_WEIGHT_SHA:
                raise ValueError('CHAMELEON_WEIGHT_SHA is not pinned yet. Set it in handoff/tools/provision.py '
                                 f'to the validated checkpoint\'s SHA-256: {digest(args.chameleon_weights)}')
            install_file(args.chameleon_weights, ROOT / 'model_weights/chameleon_best.pt', CHAMELEON_WEIGHT_SHA)
            print(f'Chameleon checkpoint verified: {CHAMELEON_WEIGHT_SHA}.')
            # The run's report.json (dataset, settings, val/test metrics) sits two levels up from weights/best.pt.
            # Install it beside the checkpoint for Mission Control, but only if it describes this checkpoint.
            report = args.chameleon_weights.resolve().parents[1] / 'report.json'
            if report.is_file() and json.loads(report.read_text()).get('checkpoint', {}).get('sha256') == CHAMELEON_WEIGHT_SHA:
                shutil.copyfile(report, ROOT / 'model_weights/chameleon_best.json')
                print('Training report installed: model_weights/chameleon_best.json.')
        if args.regression_source:
            install_fixtures(args.regression_source)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'Provisioning failed: {exc}\n')


if __name__ == '__main__':
    main()
