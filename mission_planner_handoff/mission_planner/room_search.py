"""Room-scoped policy and evidence for the MA52 simulation coverage pilot."""
from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

from keybord_control.common import utc_now, write_json_atomic
from .region_map import FRAME

CATEGORIES = ('REACHABLE_OBSERVABLE', 'OCCLUDED', 'UNREACHABLE', 'UNOBSERVABLE', 'UNKNOWN')
TERMINAL = {'SEARCH_COMPLETE', 'DEFERRED', 'FAILED', 'CANCELLED'}


def room_limits(cfg):
    limits = cfg['auto_room'].copy()
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
           not math.isfinite(v) or v <= 0 for v in limits.values()):
        raise ValueError('AUTO_ROOM limits must be positive finite numbers')
    for key in ('max_waypoints', 'max_no_gain', 'max_visits_per_candidate', 'min_new_cells'):
        if not isinstance(limits[key], int):
            raise ValueError(f'{key} must be an integer')
    if limits['max_xy_mps'] > .15 or limits['max_z_mps'] > .10 or limits['max_yaw_radps'] > .25:
        raise ValueError('AUTO_ROOM velocity exceeds the supervisor envelope')
    return limits


def coverage_partition(packet, grid):
    """Require a complete, disjoint accounting of the original free grid."""
    if packet['eligible'] != int(grid.free.sum()) or packet['total_room_cells'] != int(grid.pilot.sum()):
        raise ValueError('room denominator changed')
    groups = [packet['checked'], *(packet['remaining'][k] for k in CATEGORIES)]
    flat = [i for group in groups for i in group]
    if (any(type(i) is not int for i in flat) or len(flat) != packet['eligible']
            or set(flat) != set(np.flatnonzero(grid.free))):
        raise ValueError('invalid room coverage partition')


def completion_reason(packet):
    if packet['state'] != 'SEARCH_COMPLETE' or packet.get('selected') is not None or not packet['checked']:
        return None
    if any(c['expected_new_cells'] > 0 for c in packet['candidates']):
        return None
    unresolved = packet['remaining']
    if any(unresolved[k] for k in ('REACHABLE_OBSERVABLE', 'OCCLUDED', 'UNKNOWN')):
        return None
    unseen = {i for group in unresolved.values() for i in group}
    if unseen != set(packet.get('certified_excluded', [])):
        return None
    return 'REMAINING_EXCLUSIONS_CERTIFIED' if unseen else 'ALL_ELIGIBLE_CELLS_OBSERVED'


def choose(packet, search, pos, clearance, now):
    """Only environmental utility and swept clearance influence motion."""
    limits = search.limits
    reason = completion_reason(packet)
    if reason:
        return None, 'SEARCH_COMPLETE', reason
    # The current finite candidate lattice cannot certify exclusions over continuous space.
    if now - search.start_time >= limits['max_duration_s']:
        return None, 'DEFERRED', 'TIME_BUDGET'
    if search.attempts >= limits['max_waypoints']:
        return None, 'DEFERRED', 'WAYPOINT_BUDGET'
    if search.no_gain >= limits['max_no_gain']:
        return None, 'DEFERRED', 'NO_MEASURED_GAIN'
    if packet['state'] != 'SEARCHING':
        return None, 'DEFERRED', 'NO_SAFE_VIEW_WITH_VERIFIED_GAIN'
    options = []
    for candidate in packet['candidates']:
        key = candidate['id']
        if (search.visits[key] >= limits['max_visits_per_candidate']
                or search.disabled_until.get(key, 0) > now
                or candidate['expected_new_cells'] < limits['min_new_cells']):
            continue
        xyz = candidate['xyz']
        if np.shape(xyz) != (3,) or not np.isfinite([*xyz, candidate['yaw_rad'], candidate['score']]).all():
            raise ValueError('invalid candidate geometry')
        options.append(candidate)
    options.sort(key=lambda c: (-c['score'], c['id']))
    if options:
        for c, safe in zip(options, clearance.reachable(pos, [c['xyz'] for c in options])):
            if safe:
                return c, 'SEARCHING', 'HIGHEST_ELIGIBLE_COVERAGE_SCORE'
            search.disabled_until[c['id']] = now + limits['failed_cooldown_s']
            search.rejections.append({'id': c['id'], 'reason': 'CURRENT_SEGMENT_UNSAFE'})
        return None, 'FAILED', 'ALL_REMAINING_SEGMENTS_UNSAFE'
    return None, 'DEFERRED', 'NO_UNVISITED_SAFE_VIEW_WITH_GAIN'


def append_csv(path, row):
    new = not path.exists()
    with path.open('a', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        if new:
            writer.writeheader()
        writer.writerow(row)


class RoomSearch:
    def __init__(self, output, run, session, region, grid, launched, now):
        self.run, self.session, self.region = run, session, region
        self.world_sha, self.launched = grid.sha, launched
        self.frame_id = getattr(grid, 'frame_id', FRAME)
        self.map_source = getattr(grid, 'map_source', 'sdf_debug')
        self.limits = room_limits(grid.cfg)
        self.start_time, self.started_utc = now, utc_now()
        self.folder = Path(output) / run / session
        self.folder.mkdir(parents=True, exist_ok=False)
        self.visits = Counter()
        self.disabled_until = {}
        self.attempts = self.completed = self.no_gain = 0
        self.rejections = []
        self.state, self.reason = 'REPLANNING', 'H_START'
        self.goal = self.start_xyz = None
        self.first = self.last = self.identity = None
        self.after_leg_stamp = None
        self.token = None
        self.pending = None
        self.wait_since = now
        self.zero_confirmed = False
        self.last_status_at = -math.inf
        self.last_decision = 0
        self.closed = False
        self.stop_receipt = None
        self.trace(self.state, self.reason, now)
        with (self.folder / 'waypoint_execution.csv').open('x') as stream:
            csv.writer(stream).writerow(['leg','view_id','success','reason','position_error_m','yaw_error_deg',
                                         'expected_gain','actual_gain','fresh_stamp_ns','duration_s','trajectory'])

    def trace(self, state, reason, now):
        self.state, self.reason = state, reason
        self.last_status_at = -math.inf
        append_csv(self.folder / 'room_search_trace.csv', dict(utc=utc_now(), elapsed_s=now-self.start_time,
            state=state, reason=reason, region=self.region, attempts=self.attempts, completed=self.completed,
            goal_id=(self.goal or {}).get('id'), image_stamp_ns=self.last and self.last['stamp_ns'],
            checked=len(self.last['checked']) if self.last else None, zero_confirmed=self.zero_confirmed))

    def observe(self, packet, grid):
        identity = (packet['map_fingerprint'], packet['pose_stream_id'], packet['epoch'])
        if self.identity is not None and self.identity != identity:
            raise ValueError('ROOM_COORDINATE_VERSION_CHANGED')
        if self.last is not None and packet['stamp_ns'] == self.last['stamp_ns']:
            return False
        coverage_partition(packet, grid)
        if self.last and (packet['stamp_ns'] < self.last['stamp_ns'] or
                          not set(self.last['checked']).issubset(packet['checked'])):
            raise ValueError('ROOM_OBSERVATION_RESET')
        self.identity = identity
        self.last = packet
        if self.first is None:
            self.first = packet
            write_json_atomic(self.folder / 'before.json', packet)
        append_csv(self.folder / 'exposures.csv', dict(stamp_ns=packet['stamp_ns'],
            checked=len(packet['checked']), new_cells=packet['frame_new_cells'],
            detection_boxes=packet.get('frame_detection_count'), region_detection_records=packet['detection_records'],
            observed_track_ids=json.dumps(packet.get('frame_observed_track_ids', [])), confirmed_ids=json.dumps(packet['confirmed_track_ids']),
            tracking_log=packet.get('tracking_log')))
        return True

    def decision(self, packet, goal, reason):
        self.last_decision += 1
        with (self.folder / 'decisions.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(sequence=self.last_decision, stamp_ns=packet['stamp_ns'],
                candidates=packet['candidates'], selected=goal, reason=reason,
                rejection_log=packet.get('candidates_file'), candidate_sequence=packet.get('candidate_sequence'),
                excluded_this_decision=self.rejections, visits=dict(self.visits),
                disabled_until=self.disabled_until))+'\n')
        self.rejections.clear()

    def start_leg(self, goal, pos, now):
        self.attempts += 1
        self.zero_confirmed = False
        self.visits[goal['id']] += 1
        self.goal, self.start_xyz = goal, list(pos)
        self.trace('SEARCHING', 'FLY_TO_SELECTED_VIEW', now)

    def record_leg(self, result, trajectory, now):
        folder = self.folder / 'legs' / f'{self.attempts:03d}'
        folder.mkdir(parents=True, exist_ok=False)
        with (folder / 'trajectory.csv').open('x') as stream:
            writer = csv.writer(stream)
            writer.writerow(('stamp_ns','x_m','y_m','z_m','yaw_rad','linear_speed_mps','yaw_speed_radps','phase'))
            writer.writerows(trajectory)
        write_json_atomic(folder / 'execution.json', result)
        with (self.folder / 'waypoint_execution.csv').open('a') as stream:
            csv.writer(stream).writerow([self.attempts, self.goal['id'], result['success'], result['reason'],
                result['final_position_error_m'],result['final_yaw_error_deg'],self.goal['expected_new_cells'],
                result['actual_new_cells'],result.get('after_stamp_ns'),result['duration_s'],str(folder/'trajectory.csv')])
        if result['success']:
            self.completed += 1
            self.no_gain = self.no_gain + 1 if result['actual_new_cells'] < self.limits['min_new_cells'] else 0
        elif result['reason'] == 'OPERATOR_PAUSED':
            self.visits[self.goal['id']] -= 1
        else:
            self.disabled_until[self.goal['id']] = now + self.limits['failed_cooldown_s']
        self.after_leg_stamp = result.get('after_stamp_ns')
        self.goal = self.start_xyz = None
        self.wait_since = now

    def status(self, now):
        p = self.last
        checked = len(p['checked']) if p else None
        counts = {k:len(v) for k,v in p['remaining'].items()} if p else {}
        return dict(run_id=self.run, room_session_id=self.session, region_id=self.region, frame_id=self.frame_id,
            map_source=self.map_source, pose_source='gazebo_ground_truth', source_world_sha256=self.world_sha,
            input_launched_sha256=self.launched, state=self.state, reason=self.reason, goal=self.goal, start_xyz=self.start_xyz,
            total_room_cells=p and p['total_room_cells'], checked_count=checked, eligible=p and p['eligible'],
            unchecked_count=(p['eligible']-checked) if p else None, coverage=(checked/p['eligible']) if p and p['eligible'] else None,
            remaining_counts=counts, waypoints_completed=self.completed, waypoints_attempted=self.attempts,
            elapsed_s=(self.end_time if self.closed else now)-self.start_time, started_utc=self.started_utc,
            detection_records=p and p['detection_records'],
            detection_records_since_start=(p['detection_records']-self.first['detection_records']) if p else None,
            confirmed_targets=len(p['confirmed_track_ids']) if p else None,
            confirmed_track_ids=p and p['confirmed_track_ids'], zero_confirmed=self.zero_confirmed,
            coverage_complete=self.state == 'SEARCH_COMPLETE', all_targets_confirmed=None,
            manual_control_ready=bool(self.stop_receipt and self.stop_receipt['manual_control_ready']),
            stop_receipt=self.stop_receipt,
            exposure_stamp_ns=p and p['stamp_ns'], output_dir=str(self.folder))

    def finalize(self, state, reason, now, zero):
        self.zero_confirmed = zero
        self.end_time = now
        self.closed = True
        self.trace(state, reason, now)
        final = self.status(now)
        final.update(ended_utc=utc_now(), limits=self.limits, visits=dict(self.visits),
                     detection_record_scope='cumulative accepted coverage exposures in this region and coordinate version',
                     coordinate_version=self.identity, remaining_cells=self.last and self.last['remaining'],
                     checked_before=len(self.first['checked']) if self.first else None,
                     measured_new_cells=len(set(self.last['checked'])-set(self.first['checked'])) if self.first else None)
        if self.last:
            write_json_atomic(self.folder/'after.json',self.last)
        write_json_atomic(self.folder/'final_status.json',final)
