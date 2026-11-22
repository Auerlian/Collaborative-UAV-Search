"""Deterministic, single-room inspection suggestions. No actuator interface."""
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from target_mapping.geometry import camera_pose
from keybord_control.common import write_json_atomic
from .observation_map import Observation, visibility
from .region_map import FRAME, blocked_segments


class Planner:
    def __init__(self, m):
        self.m, self.obs = m, Observation(m)
        c = m.cfg
        self.margin = np.array([c['clearance_xy_m'], c['clearance_xy_m'], c['clearance_z_m']])
        edge = np.array(m.regions[m.region]['bounds'])
        xy = m.xyz[m.pilot & (m.indices[:,2] == 0) &
                   (m.indices[:,0] % c['candidate_stride_cells'] == 0) &
                   (m.indices[:,1] % c['candidate_stride_cells'] == 0), :2]
        positions = np.array([[x,y,z] for x,y in xy for z in c['candidate_heights_m']]).reshape(-1,3)
        fits = ((positions[:,:2] >= edge[0]+self.margin[:2]) &
                (positions[:,:2] <= edge[1]-self.margin[:2])).all(1)
        fits &= (positions[:,2] > self.margin[2]) & (positions[:,2] < m.ceiling_z-self.margin[2])
        for lo, hi in m.local_boxes:
            fits &= ~((positions >= lo-self.margin) & (positions <= hi+self.margin)).all(1)
        self.positions = positions[fits].reshape(-1,3)
        self.views, masks = [], []
        for i, pos in enumerate(self.positions):
            for yaw in np.arange(0.,360.,c['yaw_step_deg']):
                pose_fn = getattr(m, 'camera_pose', camera_pose)
                origin, rot = pose_fn(pos,Rotation.from_euler('z',yaw,degrees=True).as_quat())
                clear,_ = visibility(m,origin,rot,m.k)
                mask = np.zeros(len(m.xyz),bool)
                mask[clear] = True
                masks.append(mask[m.free])
                self.views.append((i,float(np.deg2rad(yaw))))
        self.masks = np.array(masks,dtype=bool).reshape(len(masks),int(m.free.sum()))
        reserved=set(map(tuple,c['reserved_ijk']))
        valid_cells={tuple(i) for i in m.indices[m.free]}
        if not reserved <= valid_cells:
            raise ValueError('reserved cells must belong to the selected free grid')
        self.reserved=np.array([tuple(i) in reserved for i in m.indices[m.free]],dtype=bool)
        self.valid_endpoints = int(fits.sum())
        self.rejected_endpoints = int((~fits).sum())
        self.rejected_positions = positions[~fits]
        self._clearance = None
        self._safe_endpoints = None
        self._beyond_range = None

    def _certify_range_exclusions(self, clearance):
        """A continuous-space necessary condition, independent of the finite yaw/position sample.

        Cover the entire permitted body volume. Discard a block only when one
        expanded static collision bound forbids every possible origin in it.
        Lower-bound optical range by subtracting the camera mounting radius.
        """
        m = self.m
        cells = m.xyz[m.free]
        lo = np.r_[clearance.room[0], 0.] + clearance.margin
        hi = np.r_[clearance.room[1], clearance.ceiling] - clearance.margin
        if np.any(hi <= lo):
            return np.zeros(len(cells), dtype=bool)
        edges = [np.linspace(l, h, 1 + int(np.ceil((h-l)/m.step))) for l,h in zip(lo,hi)]
        lower = np.stack(np.meshgrid(*(e[:-1] for e in edges), indexing='ij'),axis=-1).reshape(-1,3)
        upper = np.stack(np.meshgrid(*(e[1:] for e in edges), indexing='ij'),axis=-1).reshape(-1,3)
        forbidden = np.zeros(len(lower), bool)
        for a,b in clearance.boxes:
            forbidden |= ((lower >= a-clearance.margin) & (upper <= b+clearance.margin)).all(1)
        lower,upper = lower[~forbidden],upper[~forbidden]
        if not len(lower):
            # With no admissible launch volume, report a blocked mission.
            return np.zeros(len(cells), dtype=bool)
        # The same audited fixed-camera extrinsic used for visibility.
        origin,_ = camera_pose(np.zeros(3), [0.,0.,0.,1.])
        radius = np.linalg.norm(origin)
        delta = np.maximum(np.maximum(lower-cells[:,None,:], cells[:,None,:]-upper), 0.)
        nearest = np.linalg.norm(delta,axis=2).min(axis=1)
        return nearest > m.cfg['effective_range_m'] + radius + 1e-9

    def _remaining(self, reachable, static_views, observed, valid_start):
        gids = np.flatnonzero(self.m.free)
        categories = np.full(len(gids), 'UNKNOWN', dtype=object)
        if valid_start and static_views.any():
            can_see = self.masks[static_views].any(axis=0)
            categories[~can_see] = 'UNOBSERVABLE'
            categories[can_see] = 'UNREACHABLE'
            categories[self.obs.occluded[gids]] = 'OCCLUDED'
            categories[self.masks[reachable].any(axis=0)] = 'REACHABLE_OBSERVABLE'
        if self._beyond_range is not None:
            categories[self._beyond_range] = 'UNOBSERVABLE'
        return {name:gids[(~observed) & (categories == name)].tolist() for name in (
            'REACHABLE_OBSERVABLE','OCCLUDED','UNREACHABLE','UNOBSERVABLE','UNKNOWN')}

    def decide(self, pos, stamp, policy='search_priority', *, clearance=None, max_travel=None, enforce_budget=True):
        pos = np.array(pos,float)
        c, m, obs = self.m.cfg, self.m, self.obs
        p = obs.priority()[m.free]
        seen = obs.checked[m.free]
        fraction = float(seen.mean()) if len(seen) else 0.
        # At the original grounded spawn, allow a vertical departure in the
        # checked column. The floor is not treated as an obstacle during liftoff.
        start = pos.copy()
        eligible = m.region_at(pos)==m.region and self.margin[2] <= pos[2] < m.ceiling_z-self.margin[2]
        if pos[2] < self.margin[2] and abs(pos[2]-m.spawn[2]) < .06 and np.linalg.norm(pos[:2]-m.spawn[:2]) < .10:
            start[2] = min(c['candidate_heights_m'])
            eligible = not blocked_segments(pos,[start],m.local_boxes,self.margin)[0]
        edge = np.asarray(m.regions[m.region]['bounds'])
        eligible = eligible and np.all(pos[:2]>=edge[0]+self.margin[:2]) and np.all(pos[:2]<=edge[1]-self.margin[:2])
        indices = np.array([i for i,_ in self.views],dtype=int)
        reachable = (~blocked_segments(start,self.positions,m.local_boxes,self.margin)[indices]
                     if eligible else np.zeros(len(indices),bool))
        unassigned = ~(seen | self.reserved)
        new = (self.masks & unassigned).sum(1)
        dup = (self.masks & ~unassigned).sum(1)
        gain = np.sum(self.masks * np.where(unassigned,p,0),axis=1)
        n = max(1,len(seen))
        cost = np.linalg.norm(self.positions-start,axis=1)[indices]+np.linalg.norm(start-pos)
        diagonal = np.linalg.norm(np.diff(m.regions[m.region]['bounds'],axis=0))
        if clearance is not None:
            if self._clearance is not clearance:
                self._safe_endpoints = np.array([clearance.reachable(x, [x])[0] for x in self.positions],dtype=bool)
                self._beyond_range = self._certify_range_exclusions(clearance)
                self._clearance = clearance
            reachable &= clearance.reachable(start,self.positions)[indices]
            static_views = self._safe_endpoints[indices]
        else:
            static_views = np.ones(len(indices),dtype=bool)
        within_radius = np.ones(len(indices),dtype=bool)
        if max_travel is not None:
            within_radius = cost <= max_travel
            reachable &= within_radius
        scores = (c['new_weight']*new/n - c['cost_weight']*cost/diagonal - c['overlap_weight']*dup/n)
        if policy == 'search_priority':
            scores += c['gain_weight']*gain/n
        elif policy != 'coverage_only':
            raise ValueError('unknown policy')
        options = np.flatnonzero(reachable & (new>0))
        high = (~seen) & (p >= c['high_priority_threshold'])
        high_reachable = bool(np.any(self.masks[reachable][:,high]))
        state = 'SEARCHING'
        certified = self._beyond_range if clearance is not None else np.zeros(len(seen),bool)
        if seen.any() and np.all(seen | certified):
            state = 'SEARCH_COMPLETE'
        elif enforce_budget and obs.first_stamp and (stamp-obs.first_stamp)/1e9 >= c['time_budget_sim_s']:
            state = 'DEFERRED'
        elif not reachable.any():
            state = 'BLOCKED'
        elif not len(options):
            state = 'DEFERRED'
        result = dict(frame_id=getattr(m, 'frame_id', FRAME),
                      map_source=getattr(m, 'map_source', 'sdf_debug'), policy=policy,
                      source_world_sha256=m.sha,
                      region_id=m.region,state=state,coverage=fraction,unobserved_fraction=1-fraction,
                      occluded_fraction=float(obs.occluded[m.free].sum()/n),stamp_ns=int(stamp),
                      reserved_cells=int(self.reserved.sum()),high_priority_reachable=high_reachable,candidate_count=int(reachable.sum()),
                      unsafe_endpoints_rejected=self.rejected_endpoints,selected=None,blocked_reason=None)
        if state == 'BLOCKED':
            # Tell the operator what to do: every leg starts at the drone, so a drone hovering inside the
            # wall/obstacle clearance margin blocks every view even though the room has safe viewpoints.
            if not eligible or (clearance is not None and not clearance.reachable(start,[start])[0]):
                result['blocked_reason'] = (f'drone is within {self.margin[0]:.2f} m of a wall or obstacle; '
                                            'fly toward the room centre, then press H')
            else:
                result['blocked_reason'] = 'no viewpoint has a safe straight path from here; move and press H again'
        if clearance is not None:
            result.update(
                total_room_cells=int(m.pilot.sum()),
                remaining=self._remaining(reachable,static_views,seen,eligible),
                certified_excluded=np.flatnonzero(m.free)[certified & ~seen].tolist(),
                exclusion_proof='continuous_room_origin_range_bound',
            )
            excluded = ~reachable
            reasons = {
                'unsafe_endpoint': excluded & ~static_views,
                'outside_pilot_radius': excluded & static_views & ~within_radius,
                'no_safe_direct_segment': excluded & static_views & within_radius,
            }
            result['rejected_views'] = {k:np.flatnonzero(v).tolist() for k,v in reasons.items() if v.any()}
        table = []
        for j in np.flatnonzero(reachable):
            i,yaw = self.views[j]
            table.append(dict(id=int(j),xyz=self.positions[i].tolist(),yaw_rad=yaw,
                expected_new_cells=int(new[j]),expected_priority_gain=float(gain[j]/n),
                repeated_cells=int(dup[j]),travel_m=float(cost[j]),score=float(scores[j])))
        if state=='SEARCHING':
            j = int(options[np.argmax(scores[options])])
            best = next(row.copy() for row in table if row['id']==j)
            best['new_grid_indices_ijk'] = m.indices[m.free][self.masks[j] & unassigned].tolist()
            best['reason'] = 'highest utility among new-coverage views passing same-room static clearance checks'
            result['selected'] = best
        return result,table


class DecisionLog:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.sequence = 0
        self.previous = None
        self.trace = (self.directory/'planner_trace.csv').open('x', newline='')
        self.candidates = (self.directory/'candidate_scores.jsonl').open('x')
        self.writer = None

    def write(self, decision, table, frame, added, *, write_latest=True):
        self.sequence += 1
        row = {k:v for k,v in decision.items() if k not in ('selected','remaining','rejected_views','certified_excluded')}
        selected = decision['selected'] or {}
        row.update(sequence=self.sequence, source=frame['source'],run_id=frame.get('run_id'),
                   position=json.dumps(frame['position']),quaternion=json.dumps(frame['quaternion']),
                   actual_new_cells=added,selected_id=selected.get('id'),score=selected.get('score'),
                   expected_new_cells=selected.get('expected_new_cells'), detections=frame.get('count'),
                   confirmed_targets=len(set(frame['confirmed_ids'])) if 'confirmed_ids' in frame else None,
                   unlocalized_frame_detections=frame.get('count'))
        # Attribute a measured increment to a recommendation only when the
        # next exposure matches the suggested pose in the same run and epoch.
        prev = self.previous
        yaw = Rotation.from_quat(frame['quaternion']).as_euler('xyz')[2]
        matched = (prev is not None and prev[0]==frame.get('run_id') and prev[1]==frame.get('epoch')
                   and np.linalg.norm(np.asarray(frame['position'])-prev[2]['xyz']) <= .20
                   and abs(np.arctan2(np.sin(yaw-prev[2]['yaw_rad']), np.cos(yaw-prev[2]['yaw_rad']))) <= np.deg2rad(10))
        row.update(previous_view_matched=matched,measured_gain_at_previous_view=added if matched else None,
                   pose_epoch=frame.get('epoch'))
        self.previous = (frame.get('run_id'),frame.get('epoch'),selected) if selected else None
        if self.writer is None:
            self.writer = csv.DictWriter(self.trace,fieldnames=row.keys())
            self.writer.writeheader()
        self.writer.writerow(row)
        self.trace.flush()
        self.candidates.write(json.dumps(dict(sequence=self.sequence, stamp_ns=decision['stamp_ns'],
            region_id=decision['region_id'], run_id=frame.get('run_id'), candidates=table,
            rejected_views=decision.get('rejected_views',{})))+'\n')
        self.candidates.flush()
        if write_latest:
            write_json_atomic(self.directory/'next_viewpoint.json',{**decision,'source':frame['source'],
                          'run_id':frame.get('run_id'),'input_launched_sha256':frame.get('launched_sha256')})

    def close(self):
        self.trace.close()
        self.candidates.close()
