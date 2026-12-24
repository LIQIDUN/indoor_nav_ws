#!/usr/bin/env python3
"""RC-triggered, ground-relative polynomial replay over the existing MAVROS FCU link."""
from enum import IntEnum
import json
import math
from pathlib import Path
import threading
import time

from mavros_msgs.msg import Mavlink
import rosgraph
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from indoor_nav.replay_am import AMTrajectory
from indoor_nav.replay_arm import ArmOperation, ArmStow
from indoor_nav.replay_mavlink import MavrosWire, ap
from indoor_nav.replay_polynomial import Trajectory, ZERO, enu_ned, finite_number

TILT_GUIDED = 33
LAND = 9
HB_MAX_AGE = 1.7
DATA_MAX_AGE = .55
MAX_PUBLISH_GAP = .20
MAX_HEADING_DT = .05
HEADING_STAGES = ('HEADING_ALIGN', 'HEADING_SETTLE')
# Stabilize and Loiter are pilot-control modes and are not Mode 33's
# stream-timeout recovery modes. HEARTBEAT itself carries no mode reason.
PILOT_MODES = (0, 5)
SAFETY_STATES = (ap.MAV_STATE_CRITICAL, ap.MAV_STATE_EMERGENCY)
TELEMETRY = dict(HEARTBEAT=0, ATTITUDE=30, LOCAL_POSITION_NED=32, GLOBAL_POSITION_INT=33,
                 EKF_STATUS_REPORT=193, EXTENDED_SYS_STATE=245, COMMAND_ACK=77)
STREAM_HZ = dict(ATTITUDE=10, LOCAL_POSITION_NED=25, GLOBAL_POSITION_INT=10,
                 EKF_STATUS_REPORT=5, EXTENDED_SYS_STATE=10)


class FlightPhase(IntEnum):
    IDLE = 0
    ARMED_WAIT = 10
    TAKEOFF = 20
    HOVER_SETTLE = 30
    HEADING_ALIGN = 40
    HEADING_SETTLE = 50
    REPLAY = 60
    END_HOLD = 70
    LANDING = 80
    COMPLETED = 90
    MANUAL_OVERRIDE = 100
    ABORTED = 110


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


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
        self.takeoff = positive(flight, 'takeoff_height')
        trajectory_path = path.parent / replay['file']
        self.am = trajectory_path.suffix.lower() == '.json'
        if self.am:
            self.trajectory = AMTrajectory(trajectory_path, self.takeoff)
            self.trajectory.check_tilt_limits(positive(limits, 'tilt_max_deg'),
                                              positive(limits, 'tilt_rate_deg_s'),
                                              positive(limits, 'tilt_accel_deg_s2'))
        else:
            self.trajectory = Trajectory(trajectory_path)
        self.rate = finite_number(replay['publish_rate'])
        if not 25. <= self.rate <= 100.:
            raise ValueError('publish_rate must be between 25 and 100 Hz')
        self.start_hold = positive(flight, 'start_hold_time')
        self.end_hold = positive(flight, 'end_hold_time')
        arm_config = replay.get('arm_operation')
        self.arm_operation = None
        self.arm_sitl_pwm = replay.get('arm_sitl_pwm', False)
        if type(self.arm_sitl_pwm) is not bool or (self.arm_sitl_pwm and not arm_config):
            raise ValueError('arm_sitl_pwm requires an explicit arm operation')
        if arm_config:
            if not self.am:
                raise ValueError('AM arm operation requires an AM flight trajectory')
            self.arm_operation = ArmOperation(path.parent / arm_config, self.trajectory)
        heading = {'align_rate_deg_s': 5., 'settle_rate_deg_s': 3.,
                   'settle_time': 5., 'align_timeout': 60., **data['heading']}
        yaw_enu = self.trajectory.yaw if self.am else math.radians(finite_number(heading['yaw_deg']))
        self.yaw_target = wrap_angle(math.pi/2. - yaw_enu)
        self.align_rate = math.radians(positive(heading, 'align_rate_deg_s'))
        self.settle_rate = math.radians(positive(heading, 'settle_rate_deg_s'))
        self.heading_hold = positive(heading, 'settle_time')
        self.heading_timeout = positive(heading, 'align_timeout')
        self.fence = tuple(tuple(map(finite_number, limits)) for limits in limits['fence_enu_m'])
        if len(self.fence) != 3 or any(len(box) != 2 or box[0] >= box[1] for box in self.fence):
            raise ValueError('expected three ordered ENU fence intervals')
        self.start_error = positive(limits, 'start_error_m')
        self.start_speed = positive(limits, 'start_speed_mps')
        self.heading_error = math.radians(positive({'heading_error_deg': 3., **limits}, 'heading_error_deg'))
        self.tracking_error = positive(limits, 'tracking_error_m')
        self.trajectory.check_flight(self.takeoff, positive(limits, 'speed_mps'), positive(limits, 'accel_mps2'))


class Replay:
    def __init__(self):
        self.path = Path(rospy.get_param('~config')).resolve()
        config = Settings(self.path)
        self.lock = threading.RLock()
        self.status_pub = rospy.Publisher('~status', String, queue_size=10, latch=True)
        self.ref_pub = rospy.Publisher('~reference', String, queue_size=3)
        self.arm_pub = rospy.Publisher('~arm_command', JointState, queue_size=3)
        self.raw_pub = rospy.Publisher('/mavlink/to', Mavlink, queue_size=8, tcp_nodelay=True)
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
        self.last_arm_command = None
        self.arm_recovery = None
        self.trajectory_name = config.trajectory.name
        self.disarm_seen = True
        self.stage_metadata = {}
        self.publish_status()
        self.sub = rospy.Subscriber('/mavlink/from', Mavlink, self.receive,
                                    queue_size=60, tcp_nodelay=True)

    def phase_fields(self):
        phase_name = {
            'WAIT_MODE': 'IDLE', 'START_HOLD': 'HOVER_SETTLE', 'ABORT': 'ABORTED',
            'LAND': 'ABORTED' if self.land_reason else 'LANDING',
        }.get(self.phase, self.phase)
        phase = FlightPhase[phase_name]
        legacy = 'ABORT' if self.phase == 'MANUAL_OVERRIDE' else self.phase
        return dict(stage=legacy, phase_id=phase.value, phase_name=phase.name,
                    trajectory_active=(phase == FlightPhase.REPLAY))

    def publish_status(self, *, periodic=False, **metadata):
        self.status_at = time.monotonic() + 1.
        status = dict(session=self.session, mode=self.mode, t_monotonic=time.monotonic(),
                      stamp_ros_ns=rospy.Time.now().to_nsec(), ground_ned=self.ground,
                      start_monotonic=self.started, end_monotonic=self.ended,
                      trajectory=self.trajectory_name, **self.phase_fields())
        if self.config:
            status['rate_hz'] = self.config.rate
        status.update(self.stage_metadata)
        status.update(metadata)
        self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))
        if not periodic:
            rospy.loginfo('TiltGuided replay %s', status)

    def stage(self, phase, **metadata):
        self.phase = phase
        self.stage_metadata = metadata
        self.publish_status()

    def finish(self, phase, **metadata):
        self.stage(phase, **metadata)
        self.entry = None
        self.config = None
        now = time.monotonic()
        self.disarm_seen = self.get('HEARTBEAT', now, HB_MAX_AGE) is not None and not self.armed(now)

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
                if (msg.command in (ap.MAV_CMD_NAV_TAKEOFF, ap.MAV_CMD_NAV_LAND)
                    and msg.target_system == self.wire.codec.srcSystem
                    and msg.target_component == self.wire.codec.srcComponent):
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
                if self.last_arm_command is not None and self.arm_recovery is None:
                    config, angles = self.last_arm_command
                    self.arm_recovery = (config, ArmStow(angles, config.arm_operation.stow))
                    self.arm_recovery_elapsed = 0.
                    self.arm_recovery_sent_at = None
                if self.config is None:
                    return
                if self.phase == 'LAND' and self.mode == LAND:
                    if not self.saw_land:
                        self.saw_land = True
                        self.publish_status(land_confirmed=True, reason=self.land_reason)
                    return
                pilot_control = (self.mode in PILOT_MODES and msg.system_status not in SAFETY_STATES
                                 and self.armed(now) and not self.land_reason)
                self.finish('MANUAL_OVERRIDE' if pilot_control else 'ABORT',
                            reason=f'pilot or FCU changed mode to {self.mode}')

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
        if self.phase != 'ARMED_WAIT':
            self.session += 1
        self.ground = self.started = self.ended = None
        self.saw_land = False
        self.land_reason = ''
        self.last_send = None
        self.last_arm_pwm = None
        self.arm_complete = False
        self.takeoff_accepted = False
        try:
            self.config = Settings(self.path)
            self.trajectory_name = self.config.trajectory.name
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

    def send_reference(self, now, elapsed, pos, vel, yaw, yaw_rate):
        ref = self.config.trajectory
        if self.started is None:
            index = 0
            state = (ref.start, ZERO, ZERO, ZERO, ZERO)
        elif self.phase != 'REPLAY':
            index = len(ref.segments)-1
            state = (ref.end, ZERO, ZERO, ZERO, ZERO)
        else:
            index, state = ref.at(elapsed)
        local = tuple(a+b for a, b in zip(self.ground, enu_ned(state[0])))
        derivatives = (local, *(enu_ned(vector) for vector in state[1:]))
        error = math.dist(local, pos)
        if error > self.config.tracking_error:
            raise ValueError(f'tracking deviation {error:.3f} m')
        heading = (math.cos(self.yaw_ref), math.sin(self.yaw_ref), 0.)
        am_reference = {}
        if self.config.am and self.started is not None:
            if self.phase == 'REPLAY':
                tilt = ref.tilt_at(index, elapsed)
            else:
                terminal_tilt, _, _ = ref.tilt_at(index, ref.duration)
                tilt = terminal_tilt, 0., 0.
            head, head_rate, head_acc = ref.head_at(state, tilt)
            stamp = self.wire.reference(time.monotonic_ns(), derivatives, head, head_rate, head_acc)
            am_reference = dict(tilt_ref_rad=tilt[0], tilt_rate_ref_rad_s=tilt[1],
                                tilt_accel_ref_rad_s2=tilt[2], head_ref_ned=head,
                                head_rate_ref_ned=head_rate, head_acc_ref_ned=head_acc)
        else:
            stamp = self.wire.reference(time.monotonic_ns(), derivatives, heading)
        self.last_send = now
        self.ref_pub.publish(String(data=json.dumps(dict(
            session=self.session, trajectory=ref.name, elapsed=elapsed, **self.phase_fields(),
            segment=index, time_usec=stamp, monotonic=now, stamp_ros_ns=rospy.Time.now().to_nsec(),
            position_ned=local, velocity_ned=derivatives[1], acceleration_ned=derivatives[2],
            actual_position_ned=pos, actual_velocity_ned=vel, error_m=error,
            yaw_ref_ned_rad=self.yaw_ref, actual_yaw_ned_rad=yaw,
            actual_yaw_rate_rad_s=yaw_rate, **am_reference), allow_nan=False)))
        period = 1. / self.config.rate
        self.next_ref = max(self.next_ref + period, now + period*.5)

    def send_arm(self, now):
        operation = self.config.arm_operation
        if operation is None or self.phase == 'LAND':
            return
        elapsed = now - self.ended - self.config.end_hold if self.ended is not None else 0.
        complete = elapsed >= operation.duration
        angles = operation.stow if elapsed <= 0. or complete else operation.at(elapsed)
        self.publish_arm_position(self.config, angles, now, complete)
        self.arm_complete = complete

    def publish_arm_position(self, config, angles, now, complete, *, allow_pwm=True):
        operation = config.arm_operation
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = operation.joints
        msg.position = angles
        if allow_pwm and config.arm_sitl_pwm and (complete or self.last_arm_pwm is None
                                         or now - self.last_arm_pwm >= .1):
            for channel, pulse in operation.pwm(angles):
                self.wire.command(ap.MAV_CMD_DO_SET_SERVO, channel, pulse)
            self.last_arm_pwm = now
        self.arm_pub.publish(msg)
        self.last_arm_command = (config, angles) if angles != operation.stow else None

    def step_arm_recovery(self, now):
        config, trajectory = self.arm_recovery
        period = 1. / config.rate
        # A fresh Mode 33 entry is needed before another flight session can start.
        self.entry = None
        if self.arm_recovery_sent_at is not None:
            if now - self.arm_recovery_sent_at < period:
                return
            # Do not skip over intermediate setpoints after a scheduler delay.
            self.arm_recovery_elapsed += period
        complete = self.arm_recovery_elapsed >= trajectory.duration
        angles = trajectory.at(self.arm_recovery_elapsed)
        self.publish_arm_position(config, angles, now, complete, allow_pwm=self.owner_ok)
        self.arm_recovery_sent_at = now
        if complete:
            self.arm_recovery = None
            rospy.loginfo('Arm recovery stow command sent')


    def start_pose_ready(self, airborne, pos, vel):
        target = tuple(a+b for a, b in zip(self.ground, enu_ned(self.config.trajectory.start)))
        return (airborne.landed_state == ap.MAV_LANDED_STATE_IN_AIR
                and math.dist(pos, target) <= self.config.start_error
                and math.hypot(*vel) <= self.config.start_speed)

    def start_heading(self, now, yaw):
        # Native launch hover holds zero yaw rate. Seed its first OACT reference
        # from fresh attitude, bounded to one nominal step for a near-exact match.
        self.yaw_ref = yaw
        self.deadline = now + self.config.heading_timeout
        self.stable_since = None
        self.next_ref = now
        if abs(wrap_angle(self.config.yaw_target-yaw)) <= min(
                self.config.heading_error, self.config.align_rate/self.config.rate):
            self.yaw_ref = self.config.yaw_target
            self.stage('HEADING_SETTLE')
        else:
            self.stage('HEADING_ALIGN')

    def heading_ready(self, yaw, yaw_rate):
        return (abs(wrap_angle(yaw-self.config.yaw_target)) <= self.config.heading_error
                and abs(yaw_rate) <= self.config.settle_rate)

    def advance_heading(self, now, ready):
        cfg = self.config
        if self.phase == 'HEADING_ALIGN' and self.last_send is not None:
            dt = max(0., min(now-self.last_send, MAX_HEADING_DT))
            step = cfg.align_rate*dt
            error = wrap_angle(cfg.yaw_target-self.yaw_ref)
            if abs(error) <= step:
                self.yaw_ref = cfg.yaw_target
                self.stage('HEADING_SETTLE')
            else:
                self.yaw_ref = wrap_angle(self.yaw_ref + math.copysign(step, error))
        if self.phase == 'HEADING_SETTLE':
            if not ready:
                self.stable_since = None
            elif self.stable_since is None:
                self.stable_since = now
            elif now-self.stable_since >= cfg.heading_hold:
                self.started = now
                self.stage('REPLAY')

    def yaw_rate(self, now):
        # ArduPilot ATTITUDE rates are body gyro components. Project onto the
        # Euler yaw coordinate used by the absolute NED heading check.
        att = self.get('ATTITUDE', now)
        if not all(math.isfinite(x) for x in (att.roll, att.pitch, att.pitchspeed, att.yawspeed)):
            raise ValueError('invalid angular feedback')
        cos_pitch = math.cos(att.pitch)
        if abs(cos_pitch) < .1:
            raise ValueError('invalid pitch for yaw-rate estimate')
        return (att.pitchspeed*math.sin(att.roll) + att.yawspeed*math.cos(att.roll))/cos_pitch

    def request_land(self, now, reason=''):
        self.land_reason = reason
        self.deadline = now + 4.
        self.landing_deadline = now + 60.
        self.saw_land = False
        self.ack = None
        self.stage('LAND', reason=reason)
        self.wire.command(ap.MAV_CMD_NAV_LAND)
        if self.last_send is not None:
            # Leave one publish period for LAND on the queue-size-one MAVROS
            # route before resuming the hold stream pending the LAND heartbeat.
            self.next_ref = max(self.next_ref, now + 1./self.config.rate)

    def step(self, now):
        if self.arm_recovery is not None:
            self.step_arm_recovery(now)
            return
        hb = self.get('HEARTBEAT', now, HB_MAX_AGE)
        if hb is None:
            if self.mode is not None:
                self.disconnect('heartbeat timed out')
            return
        if self.config is None:
            armed = self.armed(now)
            landed = self.get('EXTENDED_SYS_STATE', now)
            if not armed:
                self.disarm_seen = True
                if self.phase == 'ARMED_WAIT':
                    self.stage('WAIT_MODE')
            elif (self.disarm_seen and self.phase != 'ARMED_WAIT' and self.mode != TILT_GUIDED
                  and landed and landed.landed_state == ap.MAV_LANDED_STATE_ON_GROUND):
                self.session += 1
                self.ground = self.started = self.ended = None
                self.stage('ARMED_WAIT')
            if self.entry is not None:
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
        if hb.system_status in SAFETY_STATES:
            self.finish('ABORT', reason='FCU reports a safety fault')
            return

        airborne = self.get('EXTENDED_SYS_STATE', now)
        try:
            pos, vel, yaw = self.pose(now)
            if airborne is None:
                raise ValueError('landed-state feedback timed out')
            self.check_actual_fence(pos, self.phase in (*HEADING_STAGES, 'REPLAY', 'END_HOLD'))
            if self.phase == 'TAKEOFF':
                result = self.command_outcome(ap.MAV_CMD_NAV_TAKEOFF)
                if not self.takeoff_accepted:
                    if result == ap.MAV_RESULT_ACCEPTED:
                        self.takeoff_accepted = True
                        self.deadline = now + 24.
                    elif result is not None or now >= self.deadline:
                        raise ValueError(f'takeoff command not confirmed, result={result}')
                if not self.takeoff_accepted:
                    return
                if self.start_pose_ready(airborne, pos, vel):
                    self.stable_since = now
                    self.stage('START_HOLD')
                elif now >= self.deadline:
                    self.request_land_on_timeout(now, airborne, 'start pose, height or speed did not settle')
                    return
            if self.phase == 'START_HOLD':
                if not self.start_pose_ready(airborne, pos, vel):
                    self.stable_since = None
                elif self.stable_since is None:
                    self.stable_since = now
                elif now-self.stable_since >= self.config.start_hold:
                    self.start_heading(now, yaw)
                if self.phase == 'START_HOLD' and now >= self.deadline:
                    self.request_land_on_timeout(now, airborne, 'start pose, height or speed did not settle')
                    return
            if self.phase == 'LAND':
                result = self.command_outcome(ap.MAV_CMD_NAV_LAND)
                if now >= self.deadline or (result is not None and result != ap.MAV_RESULT_ACCEPTED):
                    raise ValueError('native LAND request not confirmed')
                if self.last_send is None:
                    return
            if self.phase not in (*HEADING_STAGES, 'REPLAY', 'END_HOLD', 'LAND'):
                return
            if self.last_send is not None and now-self.last_send > MAX_PUBLISH_GAP:
                raise ValueError('trajectory scheduler delayed, stream stopped')
            if self.phase in HEADING_STAGES and now >= self.deadline:
                self.request_land_on_timeout(now, airborne, 'heading alignment or settling timed out')
                return
            yaw_rate = self.yaw_rate(now)
            if self.phase in HEADING_STAGES:
                ready = self.start_pose_ready(airborne, pos, vel) and self.heading_ready(yaw, yaw_rate)
                if now >= self.next_ref:
                    self.advance_heading(now, ready)
                elif not ready:
                    # Reset immediately on unstable telemetry, including between sends.
                    self.stable_since = None
            duration = self.config.trajectory.duration
            elapsed = 0. if self.started is None else now-self.started
            if self.phase == 'REPLAY' and elapsed >= duration:
                self.ended = now
                self.stage('END_HOLD')
            if now < self.next_ref:
                return
            self.send_reference(now, min(duration, elapsed), pos, vel, yaw, yaw_rate)
            if self.phase == 'END_HOLD':
                hold_complete = now-self.ended >= self.config.end_hold
                if hold_complete and (self.config.arm_operation is None or self.arm_complete):
                    self.request_land(now)
                    return
            self.send_arm(now)
        except (ValueError, OverflowError) as exc:
            reason = f'{self.land_reason} ({exc})' if self.land_reason else str(exc)
            self.finish('ABORT', reason=reason)

    def request_land_on_timeout(self, now, airborne, reason):
        # This runs only after live Mode 33, command ownership and navigation
        # checks. Native LAND is issued once, with hold streamed until handover.
        if airborne.landed_state == ap.MAV_LANDED_STATE_IN_AIR:
            self.request_land(now, reason)
        else:
            self.finish('ABORT', reason=reason)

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
                now = time.monotonic()
                self.step(now)
                if now >= self.status_at:
                    self.publish_status(periodic=True)
            time.sleep(.002)


if __name__ == '__main__':
    rospy.init_node('tilt_guided_replay')
    try:
        Replay().run()
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        rospy.logfatal('Replay cannot run: %s', exc)
        raise SystemExit(1)
