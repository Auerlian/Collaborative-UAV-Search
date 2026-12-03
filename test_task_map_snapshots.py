"""Event snapshots use only recorded frames and maps available at the event time."""
import json

from task_map_snapshots import capture


def test_capture_uses_preceding_map_and_preserves_wait_evidence(tmp_path):
    live = tmp_path / 'live'
    maps = live / 'explore'
    maps.mkdir(parents=True)
    (tmp_path / 'mission.json').write_text(json.dumps({'notes': [
        {'t': 10.0, 'note': 'drone2: waiting for drone1 to clear the route'}]}))
    frame = {'mission_t': 10.5, 'sim_t': 20.5, 'run_id': 'test', 'tasks': [], 'drones': {
        'drone2': {'nav': [1.0, 1.0, 1.0], 'wait_context': {'t': 10.0,
                   'checked_path': [[1.0, 1.0], [2.0, 1.0]], 'blocker_path': [[2.0, 0.0], [2.0, 2.0]]}}}}
    (live / 'frames.jsonl').write_text(json.dumps(frame) + '\n')
    grid = {'shape': [2, 2], 'origin': [0, 0], 'res': 1.0, 'codes': '1114'}
    for ms in (19000, 22000):
        (maps / f'{ms}.json').write_text(json.dumps(grid))
    assert capture(tmp_path) == 1
    out = tmp_path / 'task-map-snapshots'
    record = json.loads(next(out.glob('*.json')).read_text())
    assert record['map_sim_t'] == 19.0
    assert record['drones']['drone2']['wait_context']['checked_path'] == [[1.0, 1.0], [2.0, 1.0]]
    assert len(list(out.glob('*.png'))) == 1
    assert capture(tmp_path) == 0
