#!/usr/bin/env python3
"""Launch one isolated ROS1/MAVROS/native hexa test. Never uses a serial device."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time

import yaml


def binary_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Trial:
    def __init__(self, args):
        self.args = args
        self.out = args.output.resolve()
        self.out.mkdir(parents=True, exist_ok=False)
        self.events = (self.out / 'trial.jsonl').open('w', buffering=1)
        self.samples = (self.out / 'reference.jsonl').open('w', buffering=1)
        self.status_file = (self.out / 'status.jsonl').open('w', buffering=1)
        self.modes = (self.out / 'modes.jsonl').open('w', buffering=1)
        self.procs = []
        self.statuses = []
        self.refs = []
        self.mode = None
        self.armed = None
        self.land = None
        self.local = None
        self.ekf = None
        self.rc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.pwm = [1500, 1500, 1000, 1500, 1100, 1500, 1500, 1500]
        self.base = args.port
        self.replay = None

    def record(self, event, **details):
        line = dict(event=event, monotonic=time.monotonic(), **details)
        print(json.dumps(line), flush=True)
        self.events.write(json.dumps(line) + '\n')

    def start(self, filename, *args):
        with (self.out / filename).open('w') as log:
            proc = subprocess.Popen(args, cwd=self.out, stdout=log, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, start_new_session=True)
        self.procs.append(proc)
        self.record('process', pid=proc.pid, argv=args)
        return proc

    def check_pump(self):
        self.rc.sendto(struct.pack('<8H', *self.pwm), ('127.0.0.1', self.base + 9))

    def until(self, test, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() <= end:
            self.check_pump()
            if test():
                return
            time.sleep(.035)
        raise AssertionError(f'{label}: mode={self.mode}, armed={self.armed}, land={self.land}, '
                             f'ekf={self.ekf}, pos={self.local}, status={self.statuses[-3:]}')

    def tick(self, seconds):
        end = time.monotonic()+seconds
        self.until(lambda: time.monotonic()>=end, seconds+1., 'timer')

    def configure(self):
        from indoor_nav.replay_mavlink import MavrosWire, ap
        from mavros_msgs.msg import Mavlink
        from std_msgs.msg import String
        import rospy

        self.ap, self.rospy = ap, rospy
        config_path = self.args.config
        cfg = yaml.safe_load(config_path.read_text())
        cfg['trajectory']['file'] = str(config_path.parent / (self.args.trajectory+'.yaml'))
        cfg['trajectory']['publish_rate'] = self.args.rate
        cfg['heading']['yaw_deg'] = self.args.yaw
        if self.args.case == 'heading-timeout':
            cfg['heading']['align_timeout'] = 2.
        if self.args.case == 'invalid':
            cfg['flight']['takeoff_height'] = .25
        self.cfg = self.out / 'effective.yaml'
        self.cfg.write_text(yaml.safe_dump(cfg, sort_keys=False))
        defaults = self.args.ardupilot / 'Tools/autotest/default_params'
        pilot = self.out / 'pilot.parm'
        pilot.write_text('FLTMODE1 0\nFLTMODE5 5\nFLTMODE6 33\n')
        params = f'{defaults}/copter.parm,{defaults}/copter-hexa.parm,{pilot}'
        self.start('roscore.log', 'roscore', '-p', str(self.base+1))
        self.until(self.master_up, 12., 'private ROS master')
        rospy.init_node('tilt_replay_sitl_observer', disable_signals=True)
        self.wire = MavrosWire(None, 1, 255)
        self.subs = [
            rospy.Subscriber('/mavlink/from', Mavlink, self.observe, queue_size=60),
            rospy.Subscriber('/tilt_guided_replay/status', String, self.status, queue_size=50),
            rospy.Subscriber('/tilt_guided_replay/reference', String, self.reference, queue_size=200),
        ]
        self.mavros = self.start('mavros.log', 'roslaunch', 'mavros', 'apm.launch',
                                 f'fcu_url:=udp://127.0.0.1:{self.base}@', 'gcs_url:=')
        self.start('bag.log', 'rosbag', 'record', '-O', str(self.out/'flight.bag'),
                   '/tilt_guided_replay/status', '/tilt_guided_replay/reference',
                   '/mavros/state', '/mavros/local_position/pose',
                   '/mavros/local_position/velocity_local', '/mavros/imu/data', '/mavlink/to')
        self.start('sitl.log', str(self.args.sitl), '--model', 'hexa', '--speedup', '1', '--wipe',
                   '--defaults', params, '--home', f'35.363261,149.165230,584,{self.args.home_yaw}',
                   '--base-port', str(self.base), '--rc-in-port', str(self.base+9),
                   '--serial0', f'udpclient:127.0.0.1:{self.base}', '--serial1', 'none')
        if self.args.case not in ('restart',):
            self.start_replay()
        self.until(lambda: self.mode is not None, 15., 'MAVROS raw heartbeat')
        if self.args.case in ('invalid', 'restart'):
            from mavros_msgs.srv import MessageInterval
            self.tick(4.)
            request = rospy.ServiceProxy('/mavros/set_message_interval', MessageInterval)
            for message_id, hz in ((32,25.), (193,5.), (245,10.), (33,10.), (30,10.)):
                assert request(message_id, hz).success
        self.until(lambda: self.ekf == 831 and self.local is not None and self.land == 1, 95.,
                   'healthy EKF and ground feedback')
        from mavros_msgs.srv import ParamGet
        get = rospy.ServiceProxy('/mavros/param/get', ParamGet)
        values = dict((name, get(name)) for name in ('MOT_FAIL_ID','MOT_FAIL_SCALE','ARMING_CHECK'))
        assert values['MOT_FAIL_ID'].success and values['MOT_FAIL_ID'].value.integer == -1, values
        assert values['MOT_FAIL_SCALE'].success and values['MOT_FAIL_SCALE'].value.real == 1., values
        assert values['ARMING_CHECK'].success and values['ARMING_CHECK'].value.integer != 0, values
        self.record('SITL identity and Motor Fail disabled', sha256=self.args.sha256)

    def master_up(self):
        import xmlrpc.client
        try:
            return xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/replay_sitl')[0] == 1
        except OSError:
            return False

    def start_replay(self):
        self.replay = self.start(f'replay-{len(self.procs)}.log', 'roslaunch', 'indoor_nav',
                                 'tilt_guided_replay.launch', f'config:={self.cfg}')

    def observe(self, raw):
        if raw.msgid not in (0, 32, 193, 245):
            return
        try:
            pkt = self.wire.decode(raw)
        except (self.ap.MAVError, ValueError):
            return
        if pkt is None:
            return
        kind = pkt.get_type()
        if kind == 'HEARTBEAT' and pkt.autopilot == self.ap.MAV_AUTOPILOT_ARDUPILOTMEGA:
            armed = bool(pkt.base_mode & self.ap.MAV_MODE_FLAG_SAFETY_ARMED)
            if (self.mode, self.armed) != (pkt.custom_mode, armed):
                self.modes.write(json.dumps(dict(t=time.monotonic(), mode=pkt.custom_mode, armed=armed))+'\n')
            self.mode, self.armed = pkt.custom_mode, armed
        elif kind == 'LOCAL_POSITION_NED':
            self.local = (pkt.x, pkt.y, pkt.z)
        elif kind == 'EKF_STATUS_REPORT':
            self.ekf = pkt.flags
        elif kind == 'EXTENDED_SYS_STATE':
            self.land = pkt.landed_state

    def status(self, msg):
        data = json.loads(msg.data)
        self.statuses.append(data)
        self.status_file.write(msg.data+'\n')

    def reference(self, msg):
        data = json.loads(msg.data)
        self.refs.append(data)
        self.samples.write(msg.data+'\n')

    def seen(self, stage, session):
        return [item for item in self.statuses if item['stage']==stage and item['session']==session]

    def arm(self):
        self.pwm[2] = 1000
        self.pwm[4] = 1100
        self.until(lambda: self.mode == 0, 10., 'Stabilize via RC')
        self.pwm[3] = 2000
        try:
            self.until(lambda: self.armed, 8., 'manual RC rudder arm')
        finally:
            self.pwm[3] = 1500
        self.tick(.5)

    def enter(self):
        self.pwm[4] = 1900
        self.until(lambda: self.mode == 33, 6., 'TILT_GUIDED via RC')

    def report_metrics(self, session):
        refs = [row for row in self.refs if row['session'] == session]
        move = [row for row in refs if row['stage'] == 'REPLAY']
        assert len(move) > 20 and move[0]['elapsed'] < .015
        assert all(b['time_usec']>a['time_usec'] for a,b in zip(refs, refs[1:]))
        assert all(b['monotonic']-a['monotonic'] < .20 for a,b in zip(refs, refs[1:]))
        first = refs[0]
        before = refs[refs.index(move[0])-1]
        assert first['phase_id'] in (40,50) and before['phase_id'] == 50
        assert before['position_ned'] == move[0]['position_ned']
        assert before['yaw_ref_ned_rad'] == move[0]['yaw_ref_ned_rad']
        assert all(row['position_ned'] == first['position_ned']
                   and row['velocity_ned'] == [0.,0.,0.] for row in refs[:refs.index(move[0])])
        expected = {0:'IDLE', 10:'ARMED_WAIT', 20:'TAKEOFF', 30:'HOVER_SETTLE',
                    40:'HEADING_ALIGN', 50:'HEADING_SETTLE', 60:'REPLAY', 70:'END_HOLD',
                    80:'LANDING', 90:'COMPLETED', 100:'MANUAL_OVERRIDE', 110:'ABORTED'}
        for row in self.statuses + refs:
            assert row['phase_name'] == expected[row['phase_id']]
            assert row['trajectory_active'] is (row['phase_id'] == 60)
            assert row['stamp_ros_ns'] > 0
        phases = [row['phase_id'] for row in self.statuses if row['session'] == session
                  and 20 <= row['phase_id'] <= 90]
        sequence = list(dict.fromkeys(phases))
        assert sequence in ([20,30,40,50,60,70,80,90], [20,30,50,60,70,80,90]), sequence
        angle_steps = []
        for a, b in zip(refs, refs[1:]):
            diff = b['yaw_ref_ned_rad']-a['yaw_ref_ned_rad']
            delta = math.atan2(math.sin(diff), math.cos(diff))
            angle_steps.append(delta)
            dt = b['monotonic']-a['monotonic']
            assert abs(delta) <= math.radians(5.)*min(dt,.05) + 1.e-8
        if abs(sum(angle_steps)) > .01:
            assert all(step*sum(angle_steps) >= -1.e-12 for step in angle_steps)
        self.record('heading', session=session, rotation_deg=math.degrees(sum(angle_steps)),
                    first_yaw_deg=math.degrees(first['yaw_ref_ned_rad']),
                    final_yaw_deg=math.degrees(move[0]['yaw_ref_ned_rad']),
                    pre_replay_s=move[0]['monotonic']-first['monotonic'])

        gaps = [b['monotonic']-a['monotonic'] for a,b in zip(move, move[1:])]
        averages = sum(gaps)/len(gaps)
        errors = [row['error_m'] for row in move]
        finish = next(row for row in reversed(refs) if row['stage']=='END_HOLD')
        expected0, expected1 = move[0]['position_ned'], finish['position_ned']
        actual0, actual1 = move[0]['actual_position_ned'], finish['actual_position_ned']
        assert max(gaps) < .20 and finish['error_m'] < .18
        self.record('metrics', session=session, samples=len(move), mean_interval=averages,
                    max_interval=max(gaps), hz=1./averages, jitter_rms=math.sqrt(sum((g-averages)**2 for g in gaps)/len(gaps)),
                    rmse=math.sqrt(sum(e*e for e in errors)/len(errors)), max_error=max(errors),
                    terminal_error=finish['error_m'], expected_closure=math.dist(expected0, expected1),
                    actual_closure=math.dist(actual0, actual1))

    def sitl_disturbance(self, name, strength, duration_ms):
        from mavros_msgs.msg import ParamValue
        from mavros_msgs.srv import ParamSet
        set_param = self.rospy.ServiceProxy('/mavros/param/set', ParamSet)
        assert set_param(f'SIM_{name}', ParamValue(real=strength)).success
        started = time.monotonic()
        assert set_param(f'SIM_{name.split("_")[0]}_TIME', ParamValue(integer=duration_ms)).success
        return started

    def run(self):
        self.configure()
        assert not self.armed
        if self.args.case == 'invalid':
            self.until(lambda: self.replay.poll() is not None, 10., 'reject invalid config')
            assert not self.refs and not self.armed and self.mode != 33
            return
        if self.args.case == 'restart':
            self.arm()
            self.enter()
            self.start_replay()
            self.until(lambda: self.seen('WAIT_MODE', 0), 15., 'Replay waiting after already-33 connection')
            self.tick(4.)
            assert not self.refs and not self.seen('TAKEOFF', 1) and self.land == 1 and abs(self.local[2]) < .2
            self.pwm[4] = 1100
            self.until(lambda: self.mode == 0, 4., 'observe non-33 edge from ground')
            self.tick(.45)
        else:
            self.tick(.5)
            assert not self.armed and not self.refs and not self.seen('TAKEOFF', 1)
            self.arm()
        self.enter()
        self.until(lambda: self.seen('TAKEOFF', 1) or self.seen('ABORT', 1), 9., 'Replay entry')
        assert not self.seen('ABORT', 1), self.statuses[-3:]
        if self.args.case == 'heading-timeout':
            self.until(lambda: self.seen('ABORT', 1), 70., 'heading timeout abort')
            assert self.refs and not self.seen('REPLAY', 1)
            assert 'timed out' in self.seen('ABORT', 1)[-1]['reason']
            assert self.seen('LAND', 1)[0]['phase_id'] == 110
            assert not self.armed and self.mode == 9 and self.land == 1
            return
        self.until(lambda: self.refs or self.seen('ABORT', 1), 45., 'first replay setpoint')
        assert not self.seen('ABORT', 1), self.statuses[-5:]
        if self.args.case == 'align-disturbance':
            assert self.refs[0]['phase_id'] == 40
            self.tick(.8)
            disturbed_at = self.sitl_disturbance('SHOVE_X', 2., 300)
            self.until(lambda: self.seen('REPLAY', 1) or self.seen('ABORT', 1), 65., 'align after shove')
            replay = self.seen('REPLAY', 1)[0]['t_monotonic']
            unstable = [row['monotonic'] for row in self.refs
                        if disturbed_at <= row['monotonic'] < replay and row['phase_id'] == 40
                        and math.hypot(*row['actual_velocity_ned']) > .15]
            assert unstable and replay-unstable[-1] >= 5.
            self.record('position stability recovered after SITL shove',
                        last_speed_violation=unstable[-1], replay_at=replay)

        if self.args.case == 'settle-disturbance':
            self.until(lambda: self.seen('HEADING_SETTLE', 1), 65., 'heading settle')
            self.tick(2.5)
            assert not self.seen('REPLAY', 1)
            disturbed_at = self.sitl_disturbance('TWIST_Z', 75., 400)
            self.until(lambda: self.seen('REPLAY', 1) or self.seen('ABORT', 1), 40., 'settle restarts')
            replay = self.seen('REPLAY', 1)[0]['t_monotonic']
            unstable = [row['monotonic'] for row in self.refs
                        if disturbed_at <= row['monotonic'] < replay
                        and abs(row['actual_yaw_rate_rad_s']) > math.radians(3.)]
            assert unstable and replay - unstable[-1] >= 5.
            self.record('settle restarted after SITL yaw disturbance',
                        last_rate_violation=unstable[-1], replay_at=replay)

        if self.args.case == 'mavros-loss':
            self.tick(.8)
            self.mavros.send_signal(signal.SIGINT)
            self.until(lambda: self.seen('ABORT', 1), 8., 'Replay abort after FCU feedback loss')
            count = len(self.refs)
            self.until(lambda: self.mavros.poll() is not None, 8., 'isolated MAVROS shutdown')
            self.start('mavros-recovered.log', 'roslaunch', 'mavros', 'apm.launch',
                       f'fcu_url:=udp://127.0.0.1:{self.base}@', 'gcs_url:=')
            self.until(lambda: self.mode == 17, 15., 'BRAKE observed after feedback transport returns')
            self.tick(.7)
            assert len(self.refs) == count and len(self.seen('TAKEOFF', 1)) == 1
            from mavros_msgs.srv import SetMode
            self.rospy.ServiceProxy('/mavros/set_mode', SetMode)(0, 'LAND')
            self.until(lambda: self.land == 1 and not self.armed, 40., 'operator LAND after reconnect')
            return
        if self.args.case in ('takeover','kill','stall'):
            self.tick(.8)
            if self.args.case == 'takeover':
                self.pwm[2], self.pwm[4] = 1500, 1700
                self.until(lambda: self.mode == 5 and self.seen('ABORT', 1), 8., 'RC takeover')
                assert self.seen('ABORT', 1)[0]['phase_id'] == 100
                assert not self.seen('REPLAY', 1)
                count = len(self.refs)
                self.tick(1.5)
                assert self.mode == 5 and len(self.refs) <= count+1 and not self.seen('LAND', 1)
                self.pwm[4] = 1900
                self.tick(1.5)
                assert self.mode == 5
            else:
                import rosnode
                import xmlrpc.client
                import rosgraph
                node = rosnode.get_api_uri(rosgraph.Master('/replay_sitl'), '/tilt_guided_replay')
                pid = xmlrpc.client.ServerProxy(node).getPid('/replay_sitl')[2]
                if self.args.case == 'kill':
                    self.replay.send_signal(signal.SIGINT)
                else:
                    os.kill(pid, signal.SIGSTOP)
                try:
                    self.until(lambda: self.mode == 17, 6., 'firmware BRAKE after replay loss')
                finally:
                    if self.args.case == 'stall':
                        os.kill(pid, signal.SIGCONT)
                count = len(self.refs)
                self.tick(.6)
                assert len(self.refs) == count and self.mode == 17
                if self.args.case == 'stall':
                    self.until(lambda: self.seen('ABORT', 1), 5., 'abort after reference stall')
                    assert self.seen('ABORT', 1)[0]['phase_id'] == 110
                    assert not self.seen('REPLAY', 1)
            from mavros_msgs.srv import SetMode
            self.rospy.ServiceProxy('/mavros/set_mode', SetMode)(0, 'LAND')
            self.until(lambda: self.land == 1 and not self.armed, 40., 'operator normal LAND')
            return

        self.until(lambda: self.seen('COMPLETED', 1) or self.seen('ABORT', 1), 85., 'complete first task')
        assert self.seen('COMPLETED', 1) and self.mode == 9 and not self.armed
        self.report_metrics(1)
        if self.args.case == 'twice':
            self.arm()
            self.enter()
            self.until(lambda: self.seen('COMPLETED', 2) or self.seen('ABORT', 2), 85., 'complete second task')
            assert self.seen('COMPLETED', 2), self.statuses[-6:]
            self.report_metrics(2)
            grounds = [self.seen('TAKEOFF', i)[0]['ground_ned'] for i in (1,2)]
            assert math.dist(*grounds) > .8 and self.seen('COMPLETED', 2)[0]['end_monotonic']
            stamps = [r['time_usec'] for r in self.refs]
            assert all(a<b for a,b in zip(stamps, stamps[1:]))
            self.record('second task captured new ground', grounds_ned=grounds)

    def close(self):
        for proc in reversed(self.procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=7.)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        self.rc.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ardupilot', type=Path, required=True)
    parser.add_argument('--sitl', type=Path, required=True)
    parser.add_argument('--sha256', required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--trajectory', default='line', choices=('line','hover','segments','closed','circle'))
    parser.add_argument('--rate', type=float, default=50.)
    parser.add_argument('--yaw', type=float, default=90., help='absolute ENU heading in degrees')
    parser.add_argument('--home-yaw', type=float, default=0., help='SITL initial NED yaw in degrees')
    parser.add_argument('--case', default='nominal', choices=('nominal','twice','restart','takeover','stall','kill',
                                                              'heading-timeout','invalid','mavros-loss','align-disturbance','settle-disturbance'))
    args = parser.parse_args()
    args.sitl = args.sitl.resolve()
    args.config = args.config.resolve()
    args.ardupilot = args.ardupilot.resolve()
    if binary_hash(args.sitl) != args.sha256:
        parser.error('frozen SITL SHA-256 mismatch')
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{args.port+1}', ROS_IP='127.0.0.1',
                      ROS_HOME=str(args.output.resolve()/'ros_home'))
    os.environ.pop('ROS_HOSTNAME', None)
    trial = Trial(args)
    try:
        trial.run()
        trial.record('PASS', case=args.case)
    except Exception as exc:
        trial.record('FAIL', reason=repr(exc))
        raise
    finally:
        trial.close()
