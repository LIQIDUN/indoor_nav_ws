#!/usr/bin/env python3
"""RC-triggered, ground-relative polynomial replay over the existing MAVROS FCU link."""
import json
import math
from pathlib import Path
import threading
import time

from mavros_msgs.msg import Mavlink
import rosgraph
import rospy
from std_msgs.msg import String
import yaml

from indoor_nav.replay_mavlink import MavrosWire, ap
from indoor_nav.replay_polynomial import Trajectory, ZERO, enu_ned, finite_number

TILT_GUIDED = 33
LAND = 9
HB_MAX_AGE = 1.7
DATA_MAX_AGE = .55
MAX_PUBLISH_GAP = .20
TELEMETRY = dict(HEARTBEAT=0, ATTITUDE=30, LOCAL_POSITION_NED=32, GLOBAL_POSITION_INT=33,
                 EKF_STATUS_REPORT=193, EXTENDED_SYS_STATE=245, COMMAND_ACK=77)
STREAM_HZ = dict(ATTITUDE=10, LOCAL_POSITION_NED=25, GLOBAL_POSITION_INT=10,
                 EKF_STATUS_REPORT=5, EXTENDED_SYS_STATE=10)


def positive(mapping, key):
    result = finite_number(mapping[key])
    if result <= 0.:
        raise ValueError(f'{key} must be positive')
    return result


class Settings:
    def __init__(self, path):
        with path.open() as stream:
            data = yaml.safe_load(stream)
        replay, flight, limits = data['trajectory'], data['flight'], data['limits']
        self.trajectory = Trajectory(path.parent / replay['file'])
        self.rate = finite_number(replay['publish_rate'])
        if not 25. <= self.rate <= 100.:
            raise ValueError('publish_rate must be between 25 and 100 Hz')
        self.takeoff = positive(flight, 'takeoff_height')
        self.start_hold = positive(flight, 'start_hold_time')
        self.end_hold = positive(flight, 'end_hold_time')
        self.yaw = math.radians(finite_number(data['heading']['yaw_deg']))
        self.head_ned = enu_ned((math.cos(self.yaw), math.sin(self.yaw), 0.))
        self.fence = tuple(tuple(map(finite_number, limits)) for limits in limits['fence_enu_m'])
        if len(self.fence) != 3 or any(len(box) != 2 or box[0] >= box[1] for box in self.fence):
            raise ValueError('expected three ordered ENU fence intervals')
        self.start_error = positive(limits, 'start_error_m')
        self.start_speed = positive(limits, 'start_speed_mps')
        self.heading_error = math.radians(positive(limits, 'heading_error_deg'))
        self.tracking_error = positive(limits, 'tracking_error_m')
        self.trajectory.check_flight(self.takeoff, positive(limits, 'speed_mps'), positive(limits, 'accel_mps2'))


class Replay:
    def __init__(self):
        self.path = Path(rospy.get_param('~config')).resolve()
        config = Settings(self.path)
        self.lock = threading.RLock()
        self.status_pub = rospy.Publisher('~status', String, queue_size=10, latch=True)
        self.ref_pub = rospy.Publisher('~reference', String, queue_size=3)
        self.raw_pub = rospy.Publisher('/mavlink/to', Mavlink, queue_size=1, tcp_nodelay=True)
        self.wire = MavrosWire(self.raw_pub, int(rospy.get_param('~fcu_system_id', 1)),
                               int(rospy.get_param('~sender_system_id', 255)))
        self.master = rosgraph.Master(rospy.get_name())
        self.rx = {}
        self.mode = None
        self.entry = None
        self.config = None
        self.phase = 'WAIT_MODE'
        self.session = 0
        self.owner_ok = False
        self.owner_check_at = 0.
        self.stream_setup_at = 0.
        self.stream_index = 0
        self.ground = None
        self.started = None
        self.ended = None
        self.land_reason = ''
        self.saw_land = False
        self.ack = None
        self.last_position_boot = None
        self.publish_status(trajectory=config.trajectory.name)
        self.sub = rospy.Subscriber('/mavlink/from', Mavlink, self.receive,
                                    queue_size=60, tcp_nodelay=True)

    def publish_status(self, **metadata):
        config = self.config
        status = dict(session=self.session, stage=self.phase, mode=self.mode, t_monotonic=time.monotonic(),
                      ground_ned=self.ground, start_monotonic=self.started, end_monotonic=self.ended)
        if config:
            status.update(trajectory=config.trajectory.name, rate_hz=config.rate)
        status.update(metadata)
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        rospy.loginfo('TiltGuided replay %s', status)

    def stage(self, phase, **metadata):
        self.phase = phase
        self.publish_status(**metadata)

    def finish(self, phase, **metadata):
        self.stage(phase, **metadata)
        self.entry = None
        self.config = None
        self.phase = 'WAIT_MODE'

    def receive(self, raw):
        if raw.msgid not in TELEMETRY.values():
            return
        with self.lock:
            try:
                msg = self.wire.decode(raw)
            except (ap.MAVError, ValueError):
                return
            if msg is None:
                return
            name = msg.get_type()
            if name == 'HEARTBEAT' and msg.autopilot != ap.MAV_AUTOPILOT_ARDUPILOTMEGA:
                return
            now = time.monotonic()
            prior = self.rx.get(name)
            self.rx[name] = (msg, now)
            if name == 'LOCAL_POSITION_NED':
                if self.last_position_boot is not None and msg.time_boot_ms + 1000 < self.last_position_boot:
                    self.disconnect('FCU time reset')
                self.last_position_boot = msg.time_boot_ms
            if name == 'COMMAND_ACK':
                if msg.target_system == self.wire.codec.srcSystem and msg.target_component == self.wire.codec.srcComponent:
                    self.ack = msg.command, msg.result, now
            if name != 'HEARTBEAT':
                return
            previous = self.mode if prior and now-prior[1] <= HB_MAX_AGE else None
            if previous is None and self.config is not None:
                self.disconnect('heartbeat reconnected')
                self.rx['HEARTBEAT'] = (msg, now)
            self.mode = msg.custom_mode
            if self.mode == TILT_GUIDED and previous is not None and previous != TILT_GUIDED:
                self.entry = now
            if self.mode != TILT_GUIDED:
                self.entry = None
                if self.config is None:
                    return
                if self.phase == 'LAND' and self.mode == LAND:
                    if not self.saw_land:
                        self.saw_land = True
                        self.publish_status(land_confirmed=True, reason=self.land_reason)
                    return
                self.finish('ABORT', reason=f'pilot or FCU changed mode to {self.mode}')

    def get(self, name, now, age=DATA_MAX_AGE):
        row = self.rx.get(name)
        if row is not None and now-row[1] <= age:
            return row[0]
        return None

    def disconnect(self, reason):
        if self.config is not None:
            self.finish('ABORT', reason=reason)
        self.mode = self.entry = self.ack = None
        self.rx.clear()
        self.stream_setup_at = 0.
        self.stream_index = 0

    def previous_owner_clear(self):
        publishers, _, _ = self.master.getSystemState()
        for topic, nodes in publishers:
            if topic == '/mavlink/to' and any(n != rospy.get_name() for n in nodes):
                return False
            if topic == '/mavros/setpoint_position/local' and nodes:
                return False
        for node in ('/v0_nav_watchdog', '/v0_nav_manager'):
            if (rospy.get_param(node+'/enable_control', False) and
                    not rospy.get_param(node+'/dry_run', True)):
                return False
        return True

    def armed(self, now):
        heartbeat = self.get('HEARTBEAT', now, HB_MAX_AGE)
        return heartbeat is not None and bool(heartbeat.base_mode & ap.MAV_MODE_FLAG_SAFETY_ARMED)

    def pose(self, now):
        local = self.get('LOCAL_POSITION_NED', now)
        ekf = self.get('EKF_STATUS_REPORT', now)
        att = self.get('ATTITUDE', now)
        needed = ap.EKF_ATTITUDE | ap.EKF_VELOCITY_HORIZ | ap.EKF_VELOCITY_VERT | ap.EKF_POS_VERT_ABS
        if local is None or ekf is None or att is None:
            raise ValueError('navigation feedback timed out')
        if (ekf.flags & needed != needed or
                not ekf.flags & (ap.EKF_POS_HORIZ_ABS | ap.EKF_POS_HORIZ_REL) or
                ekf.flags & (ap.EKF_GPS_GLITCHING | ap.EKF_UNINITIALIZED | ap.EKF_CONST_POS_MODE)):
            raise ValueError(f'EKF navigation unhealthy, flags={ekf.flags}')
        p, v = (local.x, local.y, local.z), (local.vx, local.vy, local.vz)
        if not all(math.isfinite(x) for x in (*p, *v, att.yaw)):
            raise ValueError('invalid navigation feedback')
        return p, v, att.yaw

    def check_actual_fence(self, ned, airborne):
        for i, (value, (low, high)) in enumerate(zip(enu_ned(ned), self.config.fence)):
            if value > high or ((i != 2 or airborne) and value < low):
                raise ValueError('actual position outside fixed ENU fence')

    def begin(self, now):
        edge = self.entry
        self.entry = None
        self.session += 1
        self.ground = self.started = self.ended = None
        self.saw_land = False
        self.land_reason = ''
        try:
            self.config = Settings(self.path)
            if not self.owner_ok or self.raw_pub.get_num_connections() == 0:
                raise ValueError('no exclusive MAVROS command route')
            if now-edge > .5 or not self.armed(now):
                raise ValueError('no current armed entry')
            landed = self.get('EXTENDED_SYS_STATE', now)
            if landed is None or landed.landed_state != ap.MAV_LANDED_STATE_ON_GROUND:
                raise ValueError('no confirmed ground state at entry')
            pos, vel, yaw = self.pose(now)
            global_pos = self.get('GLOBAL_POSITION_INT', now)
            local_pos = self.get('LOCAL_POSITION_NED', now)
            if global_pos is None or abs(global_pos.time_boot_ms-local_pos.time_boot_ms) > 200:
                raise ValueError('no paired EKF-local and Home altitude samples')
            if math.sqrt(sum(x*x for x in vel)) > self.config.start_speed:
                raise ValueError('ground position is not stationary')
            self.check_actual_fence(pos, False)
            self.config.trajectory.check_fence(enu_ned(pos), self.config.fence)
        except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
            self.finish('ABORT', reason=str(exc))
            return
        self.ground = pos
        relative_home = global_pos.relative_alt*.001
        self.home_down = pos[2] + relative_home
        self.heading_at_entry = yaw
        self.ack = None
        self.deadline = now + 3.
        self.stage('TAKEOFF', home_down_ned=self.home_down, yaw_at_entry_ned=yaw,
                   takeoff_above_home_m=relative_home+self.config.takeoff)
        self.wire.command(ap.MAV_CMD_NAV_TAKEOFF, 0., 0., 0., 0., 0., 0.,
                          relative_home + self.config.takeoff)

    def command_outcome(self, command):
        return self.ack[1] if self.ack and self.ack[0] == command else None

    def send_reference(self, now, elapsed, pos, vel, endpoint=False):
        ref = self.config.trajectory
        if endpoint:
            index = len(ref.segments)-1
            state = (ref.end, ZERO, ZERO, ZERO, ZERO)
        else:
            index, state = ref.at(elapsed)
        local = tuple(a+b for a, b in zip(self.ground, enu_ned(state[0])))
        derivatives = (local, *(enu_ned(vector) for vector in state[1:]))
        error = math.dist(local, pos)
        if error > self.config.tracking_error:
            raise ValueError(f'tracking deviation {error:.3f} m')
        stamp = self.wire.reference(time.monotonic_ns(), derivatives, self.config.head_ned)
        self.last_send = now
        self.ref_pub.publish(String(data=json.dumps(dict(
            session=self.session, trajectory=ref.name, stage=self.phase, elapsed=elapsed,
            segment=index, time_usec=stamp, monotonic=now, position_ned=local,
            velocity_ned=derivatives[1], acceleration_ned=derivatives[2],
            actual_position_ned=pos, actual_velocity_ned=vel, error_m=error), allow_nan=False)))
        period = 1. / self.config.rate
        self.next_ref = max(self.next_ref + period, now + period*.5)

    def request_land(self, now, reason=''):
        self.land_reason = reason
        self.deadline = now + 4.
        self.landing_deadline = now + 60.
        self.saw_land = False
        self.ack = None
        self.stage('LAND', reason=reason)
        self.wire.command(ap.MAV_CMD_NAV_LAND)

    def step(self, now):
        hb = self.get('HEARTBEAT', now, HB_MAX_AGE)
        if hb is None:
            if self.mode is not None:
                self.disconnect('heartbeat timed out')
            return
        if self.entry is not None and self.config is None:
            self.begin(now)
        if self.config is None:
            if now >= self.stream_setup_at and self.mode != TILT_GUIDED and self.raw_pub.get_num_connections() > 0:
                # The existing routes and stream rates are left alone when they supply fresh feedback.
                label, hz = list(STREAM_HZ.items())[self.stream_index]
                self.stream_index = (self.stream_index + 1) % len(STREAM_HZ)
                self.stream_setup_at = now + (.25 if self.stream_index else 3.)
                if self.get(label, now, .28) is None:
                    self.wire.command(ap.MAV_CMD_SET_MESSAGE_INTERVAL, TELEMETRY[label], 1.e6/hz)
            return
        if self.phase == 'LAND' and self.saw_land:
            landed = self.get('EXTENDED_SYS_STATE', now)
            if landed and landed.landed_state == ap.MAV_LANDED_STATE_ON_GROUND and not self.armed(now):
                self.finish('ABORT' if self.land_reason else 'COMPLETED', reason=self.land_reason)
            elif now > self.landing_deadline:
                self.finish('ABORT', reason='native landing not confirmed')
            return
        if self.mode != TILT_GUIDED or not self.armed(now) or not self.owner_ok:
            self.finish('ABORT', reason='mode, arming or command ownership lost')
            return
        if hb.system_status in (ap.MAV_STATE_CRITICAL, ap.MAV_STATE_EMERGENCY):
            self.finish('ABORT', reason='FCU reports a safety fault')
            return

        airborne = self.get('EXTENDED_SYS_STATE', now)
        try:
            pos, vel, yaw = self.pose(now)
            if airborne is None:
                raise ValueError('landed-state feedback timed out')
            self.check_actual_fence(pos, self.phase in ('REPLAY', 'END_HOLD'))
            if self.phase == 'TAKEOFF':
                result = self.command_outcome(ap.MAV_CMD_NAV_TAKEOFF)
                if result == ap.MAV_RESULT_ACCEPTED:
                    self.stable_since = None
                    self.deadline = now + 24.
                    self.stage('START_HOLD')
                elif result is not None or now >= self.deadline:
                    raise ValueError(f'takeoff command not confirmed, result={result}')
            elif self.phase == 'START_HOLD':
                target = tuple(a+b for a, b in zip(self.ground, enu_ned(self.config.trajectory.start)))
                yaw_error = math.atan2(math.sin(yaw-math.pi/2.+self.config.yaw),
                                       math.cos(yaw-math.pi/2.+self.config.yaw))
                stable = (airborne.landed_state == ap.MAV_LANDED_STATE_IN_AIR and
                          math.dist(pos, target) <= self.config.start_error and
                          math.sqrt(sum(v*v for v in vel)) <= self.config.start_speed and
                          abs(yaw_error) <= self.config.heading_error)
                if not stable:
                    self.stable_since = None
                elif self.stable_since is None:
                    self.stable_since = now
                elif now-self.stable_since >= self.config.start_hold:
                    self.started = self.next_ref = now
                    self.stage('REPLAY')
                    self.send_reference(now, 0., pos, vel)
                if self.phase == 'START_HOLD' and now >= self.deadline:
                    raise ValueError('start pose, height, speed or heading did not settle')
            elif self.phase in ('REPLAY', 'END_HOLD', 'LAND'):
                if self.phase == 'LAND':
                    result = self.command_outcome(ap.MAV_CMD_NAV_LAND)
                    if now >= self.deadline or (result is not None and result != ap.MAV_RESULT_ACCEPTED):
                        raise ValueError('native LAND request not confirmed')
                    if self.ended is None:
                        return  # pre-stream safety landing has no active terminal reference
                if now-self.last_send > MAX_PUBLISH_GAP:
                    raise ValueError('trajectory scheduler delayed, stream stopped')
                if now < self.next_ref:
                    return
                duration = self.config.trajectory.duration
                elapsed = now-self.started
                if self.phase == 'REPLAY' and elapsed >= duration:
                    self.ended = now
                    self.stage('END_HOLD')
                self.send_reference(now, min(duration, elapsed), pos, vel, self.phase != 'REPLAY')
                if self.phase == 'END_HOLD' and now-self.ended >= self.config.end_hold:
                    self.request_land(now)
        except (ValueError, OverflowError) as exc:
            # Before a stream, the FCU waits in hover. Request a single native LAND
            # only with live 33, confirmed airborne state and healthy position feedback.
            if (self.phase == 'START_HOLD' and airborne and
                    airborne.landed_state == ap.MAV_LANDED_STATE_IN_AIR and now >= self.deadline):
                try:
                    self.pose(now)
                except ValueError:
                    pass
                else:
                    self.request_land(now, str(exc))
                    return
            self.finish('ABORT', reason=str(exc))

    def run(self):
        while not rospy.is_shutdown():
            now = time.monotonic()
            if now >= self.owner_check_at:
                self.owner_check_at = now + .5
                try:
                    self.owner_ok = self.previous_owner_clear()
                except (OSError, rosgraph.MasterError, rosgraph.MasterFailure):
                    self.owner_ok = False
            with self.lock:
                self.step(time.monotonic())
            time.sleep(.002)


if __name__ == '__main__':
    rospy.init_node('tilt_guided_replay')
    try:
        Replay().run()
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        rospy.logfatal('Replay cannot run: %s', exc)
        raise SystemExit(1)
