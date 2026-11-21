"""Sequence measured waypoint executions under one revocable MA52 room grant."""
import json
import re
import time

from std_msgs.msg import String
from keybord_control.supervisor import STATUS_QOS
from .room_search import RoomSearch, choose, completion_reason
from .waypoint_geometry import validate_view


def valid_id(value):
    return isinstance(value, str) and bool(re.fullmatch('[0-9a-f]{32}', value))


def zero_output(status):
    command = status.get('command_body_frame', {})
    keys = ('forward_x_mps', 'left_y_mps', 'up_z_mps', 'yaw_z_radps')
    return all(command.get(key) == 0. for key in keys)


class RoomController:
    def __init__(self, executor, output):
        self.e = executor
        self.output = output
        self.room = None
        self.pub = executor.create_publisher(String, '/mission_planner/auto_room/status', STATUS_QOS)

    def send(self, phase, velocity=(0.,0.,0.,0.), reason=''):
        r = self.room
        token = r.token
        if phase == 'STOP' and self.e.status.get('room_session_id') == r.session:
            # A resume may issue a new grant just as the fixed room budget expires.
            token = self.e.status.get('auto_task_id')
        if token or phase == 'STOP':
            self.e.request.publish(String(data=json.dumps(dict(run_id=r.run, task_id=token, room_session_id=r.session,
                region_id=r.region, sent=time.monotonic(), phase=phase, body_velocity=velocity, reason=reason))))

    def stop(self, state, reason, now):
        r = self.room
        if r.pending or r.closed:
            return
        self.send('STOP', reason=reason)
        r.zero_confirmed = False
        r.pending = (state, reason, now)
        if self.e.task and self.e.task.get('room_session_id') == r.session:
            # STOP has revoked this segment, including its yaw setpoint. No inter-leg HOLD follows it.
            self.e.finish(False, reason, release=False)
        r.trace('STOPPING', reason, now)

    def publish(self, now):
        r = self.room
        if now-r.last_status_at >= r.limits['status_period_s']:
            self.pub.publish(String(data=json.dumps(r.status(now))))
            r.last_status_at = now

    def finalized(self, state, reason, now, zero):
        r = self.room
        try:
            if r.first:
                from .waypoint_executor import coverage_png
                coverage_png(r.folder/'coverage_before.png', self.e.grid, r.first)
                coverage_png(r.folder/'coverage_after.png', self.e.grid, r.last)
            r.finalize(state, reason, now, zero)
        except OSError as exc:
            self.e.get_logger().error(f'AUTO_ROOM final audit write failed: {exc}')
            state = 'FAILED'
            r.closed, r.end_time = True, now
            r.state, r.reason = state, f'FINAL_AUDIT_WRITE_FAILED: {exc}'
            r.last_status_at = float('-inf')
        r.token = None
        self.publish(now)
        if state == 'SEARCH_COMPLETE':
            status = r.status(now)
            for line in ('Search complete', f'Region: {r.region}',
                         f"Coverage: {status['checked_count']}/{status['eligible']}",
                         f'Waypoints: {r.completed}', 'Auto velocity: ZERO', 'Manual control: READY'):
                print(f'[AUTO_ROOM] {line}', flush=True)

    def acknowledge(self, now):
        e, r = self.e, self.room
        state, reason, since = r.pending
        s = e.status
        fresh = e.status_time > since and now-e.status_time <= r.limits['status_max_age_s'] and s.get('run_id') == r.run
        if fresh and s.get('room_session_id') != r.session:
            zero = zero_output(s)
            released = (s.get('room_session_id') is None and s.get('auto_task_id') is None
                        and s.get('auto_kind') is None and not s.get('room_paused'))
            manual = (released and s.get('flight_state') == 'FLYING' and s.get('motors_enabled') is True
                      and s.get('manual_input_ready') is True and s.get('control_mode') in ('KEYBOARD', 'MOUSE_YAW') and s.get('keyboard_active') is True
                      and not s.get('external_command_fault') and not s.get('fatal_error'))
            if state == 'SEARCH_COMPLETE':
                receipt = s.get('last_room_release') or {}
                if (receipt.get('room_session_id') == r.session and receipt.get('reason') != reason):
                    self.finalized('FAILED', 'COMPLETION_RELEASE_INTERRUPTED: '+str(receipt.get('reason')),now,zero)
                    return
                if (zero and manual and e.task is None and receipt.get('room_session_id') == r.session
                        and receipt.get('reason') == reason):
                    r.stop_receipt = dict(supervisor_status_utc=s.get('status_utc'), release=receipt,
                        manual_control_ready=True, command_body_frame=s['command_body_frame'],
                        flight_state=s['flight_state'], control_mode=s['control_mode'],
                        motors_enabled=s['motors_enabled'], auto_task_id=None, room_session_id=None)
                    self.finalized(state,reason,now,True)
                    return
            elif (zero and released) or state in ('CANCELLED','FAILED'):
                self.finalized(state,reason,now,zero)
                return
        if now-since >= r.limits['stop_ack_s']:
            self.finalized('FAILED', reason+'; ZERO_RELEASE_ACK_TIMEOUT',now,False)
        elif s.get('room_session_id') == r.session:
            self.send('STOP',reason=reason)

    def new(self, now):
        e = self.e
        s = e.status
        token, session = s.get('auto_task_id'), s.get('room_session_id')
        if not e.run or s.get('run_id') != e.run or not valid_id(session) or not valid_id(token):
            return
        if s.get('auto_kind') != 'ROOM':
            return
        region = e.grid.region_at(e.pose['xyz']) if e.pose else None
        if self.room and not self.room.closed:
            return
        r = RoomSearch(self.output,e.run,session,region,e.grid,e.launched,now)
        self.room = r
        r.token = token
        e.last_id = token
        if region is None:
            self.stop('DEFERRED','OUT_OF_REGION',now)
            return
        self.send('ROOM_HOLD')
        e.select_region(region)

    def active(self, now):
        e, r = self.e, self.room
        s = e.status
        if now-e.status_time > r.limits['status_max_age_s'] or e.run != r.run or e.launched != r.launched:
            self.stop('FAILED','CONTROL_OR_SIMULATION_SOURCE_LOST',now)
            return
        if s.get('room_session_id') != r.session:
            reason = s.get('room_reason') or s.get('auto_reason') or 'CONTROL_AUTHORITY_LOST'
            operator = reason in ('operator X','operator L','manual input','manual mode switch','focus lost','operator_stop')
            self.stop('CANCELLED' if operator else 'FAILED', reason, now)
            return
        if e.pose is None or now-e.pose_time > r.limits['pose_max_age_s'] or not s.get('pose_fresh'):
            self.stop('FAILED','METRIC_POSE_TIMEOUT',now)
            return
        if e.grid.region_at(e.pose['xyz']) != r.region:
            self.stop('DEFERRED','OUT_OF_REGION',now)
            return
        if now-r.start_time >= r.limits['max_duration_s']:
            self.stop('DEFERRED','TIME_BUDGET',now)
            return
        if s.get('room_paused'):
            if r.state != 'PAUSED':
                if e.task:
                    e.finish(False,'OPERATOR_PAUSED')
                r.token = None
                r.zero_confirmed = zero_output(s)
                r.trace('PAUSED', 'OPERATOR_PAUSED',now)
            return
        token = s.get('auto_task_id')
        if s.get('auto_kind') != 'ROOM' or not valid_id(token) or not s.get('motors_enabled') or s.get('flight_state') != 'FLYING':
            self.stop('FAILED','FLIGHT_AUTHORITY_LOST',now)
            return
        if token != r.token:
            if r.state != 'PAUSED':
                self.stop('FAILED','UNEXPECTED_AUTHORITY_CHANGE',now)
                return
            r.token = token
            e.last_id = token
            r.wait_since = now
            r.zero_confirmed = False
            r.trace('REPLANNING','H_RESUME_REVALIDATE',now)
        if e.task is None:
            self.send('ROOM_HOLD')
        packet = e.packet or {}
        try:
            # The active segment already received authorization from a fresh
            # planner packet when it started. Continue that bounded waypoint if
            # the camera stream briefly stalls; freshness is still required
            # before selecting another segment, and run/map/room/future-stamp
            # checks remain active while this segment runs.
            max_age = float('inf') if e.task is not None else r.limits['exposure_max_age_s']
            validate_view(packet,e.grid,r.run,r.launched,now,e.pose['stamp'],False,max_age)
        except (ValueError,KeyError,TypeError) as exc:
            if e.task or now-r.wait_since >= r.limits['input_wait_s']:
                local_rx_age=(now-e.packet_received_at if e.packet_received_at is not None else None)
                diagnostic=(f"NO_VALID_EXPOSURE: {exc}; packet_stamp_ns={packet.get('stamp_ns')}; "
                            f"pose_stamp_ns={e.pose['stamp']}; executor_packet_rx_age_s={local_rx_age}; "
                            f"executor_packet_rx_count={e.packet_received_count}")
                self.stop('DEFERRED',diagnostic,now)
            return
        r.observe(packet,e.grid)
        reason = completion_reason(packet)
        if reason:
            # Valid exposures may finish coverage during translation or yaw alignment.
            # Retire the old setpoint before the leg controller can issue another velocity.
            if e.task:
                e.latest = packet
            self.stop('SEARCH_COMPLETE',reason,now)
            r.decision(packet,None,reason)
            return
        if e.task is not None:
            try:
                e.tick_leg(now)
            except ValueError as exc:
                if str(exc) not in ('same-room swept clearance rejected the segment','single waypoint timed out'):
                    raise
                e.finish(False,str(exc))
                r.trace('REPLANNING',str(exc),now)
                return
            if e.task is None:
                r.trace('REPLANNING','SETTLED_EXPOSURE_ACCEPTED',now)
            elif e.phase=='AUTO_OBSERVING' and r.state!='OBSERVING':
                r.trace('OBSERVING','WAITING_FOR_NEW_SETTLED_EXPOSURE',now)
            elif e.phase!='AUTO_OBSERVING' and r.state=='OBSERVING':
                r.trace('SEARCHING','REACQUIRING_STABLE_POSE',now)
            return
        if s.get('control_mode')!='ROOM_HOLD' or not zero_output(s) or e.status_time <= r.wait_since:
            if now-r.wait_since > r.limits['stop_ack_s']:
                self.stop('FAILED','INTERLEG_ZERO_ACK_TIMEOUT',now)
            return
        r.zero_confirmed = True
        if r.after_leg_stamp is not None and packet['stamp_ns'] <= r.after_leg_stamp:
            if now-r.wait_since > r.limits['input_wait_s']:
                self.stop('DEFERRED','NO_NEW_REPLANNING_EXPOSURE',now)
            return
        goal,state,reason = choose(packet,r,e.pose['xyz'],e.clearance,now)
        r.decision(packet,goal,reason)
        if goal is None:
            self.stop(state,reason,now)
            return
        r.start_leg(goal,e.pose['xyz'],now)
        e.start(token,now,goal)

    def tick(self, now):
        e, r = self.e, self.room
        requested = e.status.get('auto_kind') == 'ROOM'
        if r and r.closed and e.status.get('room_session_id') != r.session:
            if not requested:
                return False
            self.room = r = None
        if r and r.closed and requested and e.status.get('room_session_id') == r.session:
            # A missing stop acknowledgement cannot leave the expired task driving.
            self.send('STOP', reason=r.reason)
            return True
        if not r and not requested:
            return False
        try:
            if not r:
                if not e.task:
                    self.new(now)
                elif not e.task.get('room_session_id'):
                    e.finish(False,'ROOM_AUTHORITY_REPLACED_WAYPOINT')
                r = self.room
            if r and not r.closed:
                if r.pending:
                    self.acknowledge(now)
                else:
                    self.active(now)
                self.publish(now)
        except (ValueError,TypeError,KeyError,OSError) as exc:
            e.get_logger().error(f'AUTO_ROOM: {exc}', throttle_duration_sec=2.)
            if self.room and not self.room.closed:
                if self.room.pending:
                    _,_,since = self.room.pending
                    self.room.pending = ('FAILED', f'STOP_OR_AUDIT_FAILED: {exc}', since)
                else:
                    self.stop('FAILED',str(exc),now)
            # If storage/identity failed before a task was created, provide no motion. The grant expires.
        return True

    def shutdown(self):
        r = self.room
        if r and not r.closed:
            self.stop('FAILED','EXECUTOR_SHUTDOWN',time.monotonic())
            self.finalized('FAILED','EXECUTOR_SHUTDOWN',time.monotonic(),False)
