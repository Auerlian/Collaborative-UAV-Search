#!/usr/bin/env python3
"""Build the reviewed source release; the licensed external assets stay separate."""
import argparse
import hashlib
import os
from pathlib import Path
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = 'mission_planner/outputs/search_integration_20261118T215917Z_Mqfm'
MEMBERS = [
    ('Operator entry point', ('README.md', 'main.py', 'run_ma52.sh', 'start_search.sh')),
    ('Source control exclusions', ('.gitignore',)),
    ('Technical handoff', ('MISSION_PLANNER_HANDOFF_EN.md', 'MISSION_PLANNER_INTERFACES_EN.md', 'GITHUB_UPLOAD_GUIDE_ZH.md', 'handoff/VALIDATION_SUMMARY.md')),
    ('Dependency provenance or installation', ('handoff/ASSET_SOURCES.md','handoff/legacy_regression_files.json','handoff/tools/*.py','handoff/tools/*.sh','handoff/tools/*.patch')),
    ('Flight, camera and detector integration', ('keybord_control/*.py','current_others/project_config.json')),
    ('Mission planning', ('mission_planner/*.py','mission_planner/config.yaml','mission_planner/view.sh','mission_planner/resources/camera_calibration.json')),
    ('3D visualization and image geometry', ('target_mapping/__init__.py','target_mapping/geometry.py','target_mapping/manual_correspondence.py','target_mapping/replay_3d_bearings.py','target_mapping/map_3d.py','target_mapping/node.py','target_mapping/tracking.py','target_mapping/uav_3d.py','target_mapping/vo.py','target_mapping/config.json','target_mapping/config/3d_map_config.yaml','target_mapping/rviz/target_mapping_3d.rviz','target_mapping/input_contract.json')),
    ('Regression or opt-in live validation', ('mission_planner/tests/*.py','target_mapping/tests/test_*.py','current_others/tests/gui_native_event_probe.py','current_others/tests/test_math_and_layout.py')),
    ('Historical transaction tests and import dependencies', tuple('human_scene_import/dataset_capture/'+n+'.py' for n in ('test_parallel_batch','parallel_batch','batch_capture','batch_sampler','capture','annotation_exporter','camera_pose_sampler','prepare_capture_world','common'))),
    ('Handoff verification', ('handoff/evidence/*',)),
    ('Historical MA52 validation evidence', tuple(EVIDENCE+'/'+n for n in ('verified_room/postflight.json','verified_room/probe/rviz_room_terminal.png','verified_room/probe/camera_room_terminal.png','room_trial_02/live_graph.json','terminal/historical_timeline.json','final_tests.log'))),
]


def sha(content):
    return hashlib.sha256(content).hexdigest()


def build(output, candidate):
    members = {}
    for role, patterns in MEMBERS:
        for pattern in patterns:
            matches = list(ROOT.glob(pattern))
            if not matches and (not candidate or role not in ('Technical handoff','Source control exclusions','Handoff verification')):
                raise ValueError(f'Required source missing: {pattern}')
            for path in matches:
                if not path.is_file() or path.is_symlink():
                    raise ValueError(f'Expected regular file: {path}')
                name = path.relative_to(ROOT).as_posix()
                if name in members:
                    raise ValueError(f'Duplicate member: {name}')
                mode = 0o755 if os.access(path, os.X_OK) else 0o644
                members[name] = (path.read_bytes(), role, mode)
    index = 'handoff/FILE_MANIFEST.txt'
    lines = ['relative_path\tpurpose\tbytes\tsha256']
    for name, (data, role, mode) in sorted(members.items()):
        lines.append(f'{name}\t{role}\t{len(data)}\t{sha(data)}')
    # A cryptographic self-hash cannot be embedded in its own content. Include
    # the manifest length and let the independent ZIP digest cover this entry.
    size = 0
    while True:
        note = f'{index}\tPackage manifest\t{size}\tSELF (covered by ZIP SHA-256)'
        manifest = ('\n'.join(lines + [note])+'\n').encode()
        if size == len(manifest):
            break
        size = len(manifest)
    members[index] = (manifest, 'Package manifest', 0o644)
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=output.parent, suffix='.zip', delete=False) as tmp:
        tmp_path = Path(tmp.name)
    try:
        with zipfile.ZipFile(tmp_path, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
            for name, (data, _, mode) in sorted(members.items()):
                info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
                info.create_system = 3
                info.external_attr = (0o100000 | mode) << 16
                archive.writestr(info, data, compress_type=zipfile.ZIP_DEFLATED)
        with zipfile.ZipFile(tmp_path) as archive:
            if archive.testzip() is not None or set(archive.namelist()) != members.keys():
                raise ValueError('ZIP integrity or member set mismatch')
            for name, (data, _, _) in members.items():
                if sha(archive.read(name)) != sha(data):
                    raise ValueError(f'ZIP content mismatch: {name}')
        tmp_path.chmod(0o644)
        os.replace(tmp_path, output)
    finally:
        tmp_path.unlink(missing_ok=True)
    if not candidate:
        (ROOT/index).write_bytes(manifest)
        output.with_suffix('.zip.sha256').write_text(f'{sha(output.read_bytes())}  {output.name}\n')
    print(f'{len(members)} members, {sum(len(item[0]) for item in members.values())} payload bytes, {output.stat().st_size} ZIP bytes')
    print(f'{sha(output.read_bytes())}  {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidate', action='store_true', help='Allow missing documentation in a preflight package')
    parser.add_argument('--output', type=Path, default=ROOT/'handoff/Mission_Planner_Team_Handoff.zip')
    opt = parser.parse_args()
    if opt.candidate and opt.output.resolve()==(ROOT/'handoff/Mission_Planner_Team_Handoff.zip').resolve():
        parser.error('Give preflight packages a separate --output path.')
    build(opt.output.resolve(), opt.candidate)
