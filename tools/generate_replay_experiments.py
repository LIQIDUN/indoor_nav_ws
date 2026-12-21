#!/usr/bin/env python3
"""Bake parameterized references into the existing TiltGuided Replay format."""
import argparse
from bisect import bisect_right
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

WORKSPACE = Path(__file__).resolve().parents[1]
EXAMPLES = Path('src/indoor_nav/config/replay/experiments')
MIN_SEGMENT = .02
KNOT_SPACING = .20
KINDS = ('circle', 'square_stop', 'square_round', 'sine_height')


def positive(mapping, name):
    value = finite_number(mapping[name])
    if value <= 0:
        raise ValueError(f'{name} must be positive')
    return value


def state(position, velocity=(0.,)*3, acceleration=(0.,)*3):
    return np.column_stack((position, velocity, acceleration))


class Cycle:
    def __init__(self, period, evaluate, cuts=(), time_to_stop=None):
        self.period = period
        self.evaluate = evaluate
        self.time_to_stop = time_to_stop
        self.cuts = tuple(sorted(set((0., *cuts)))) if cuts else ()

    def at(self, time):
        return self.evaluate(time % self.period)

    def boundaries(self, begin, end):
        for turn in range(math.floor(begin/self.period), math.ceil(end/self.period)+1):
            for cut in self.cuts:
                time = turn*self.period + cut
                if begin+1.e-9 < time < end-1.e-9:
                    yield time


def circle(options, height):
    radius = positive(options, 'diameter_m')/2
    speed = positive(options, 'speed_mps')
    omega = speed/radius

    def evaluate(time):
        angle = omega*time
        c, s = math.cos(angle), math.sin(angle)
        return state((radius*c, radius*s, height), (-speed*s, speed*c, 0.),
                     (-speed*omega*c, -speed*omega*s, 0.))

    return Cycle(2*math.pi/omega, evaluate)


def sine_height(options, height):
    low = positive(options, 'low_m')
    high = positive(options, 'high_m')
    if not low <= height <= high or high <= low:
        raise ValueError('expected 0 < low_m <= takeoff_height_m <= high_m and low_m < high_m')
    center, amplitude = (high+low)/2, (high-low)/2
    speed = positive(options, 'peak_speed_mps')
    omega = speed/amplitude

    def evaluate(time):
        s, c = math.sin(omega*time), math.cos(omega*time)
        return state((0., 0., center+amplitude*s), (0., 0., speed*c),
                     (0., 0., -speed*omega*s))

    return Cycle(2*math.pi/omega, evaluate)


def corners(side, height):
    h = side/2
    return np.array([(h,-h,height), (h,h,height), (-h,h,height), (-h,-h,height)])


def ramp(u):
    """Integral, value and derivative of smoothstep on [0,1]."""
    return u**3*(1-u/2), u*u*(3-2*u), 6*u*(1-u)


def square_stop(options, height):
    length = positive(options, 'side_m')
    speed = positive(options, 'speed_mps')
    transition = positive(options, 'corner_ramp_s')
    hold = finite_number(options.get('corner_hold_s', 0.))
    cruise = length/speed-transition
    if hold < 0. or cruise < 0.:
        raise ValueError('corner_hold_s must be nonnegative and side_m >= speed_mps * corner_ramp_s')
    leg_motion = 2*transition+cruise
    leg = leg_motion+hold
    points = corners(length, height)

    def evaluate(time):
        i = min(int(time/leg), 3)
        elapsed = time-i*leg
        origin, target = points[i], points[(i+1)%4]
        direction = (target-origin)/length
        if elapsed >= leg_motion:
            return state(target)
        if elapsed < transition:
            distance, rate, slope = ramp(elapsed/transition)
            return state(origin+direction*speed*transition*distance,
                         direction*speed*rate, direction*speed*slope/transition)
        if elapsed <= transition+cruise:
            distance = speed*(elapsed-transition/2)
            return state(origin+direction*distance, direction*speed)
        distance, rate, slope = ramp((leg_motion-elapsed)/transition)
        return state(target-direction*speed*transition*distance,
                     direction*speed*rate, -direction*speed*slope/transition)

    cuts = [i*leg+offset for i in range(4)
            for offset in (0., transition, transition+cruise, leg_motion) if offset < leg]
    def time_to_stop(time):
        elapsed = time % leg
        return max(0., leg_motion-elapsed)

    return Cycle(4*leg, evaluate, cuts, time_to_stop)


def square_round(options, height):
    side = positive(options, 'side_m')
    radius = positive(options, 'radius_m')
    speed = positive(options, 'speed_mps')
    if radius >= side/2:
        raise ValueError('radius_m must be less than half of side_m')
    points = corners(side, height)
    turn = math.pi*radius/(2*speed)
    straight = (side-2*radius)/speed
    # The radius sets the tangent points. Quintic turns match straight-leg
    # velocity and zero curvature at both ends.
    pieces = []
    starts = []
    period = 0.
    for i, corner in enumerate(points):
        incoming = (corner-points[i-1])/side
        outgoing = (points[(i+1)%4]-corner)/side
        before = state(corner-radius*incoming, speed*incoming)
        after = state(corner+radius*outgoing, speed*outgoing)
        following = state(points[(i+1)%4]-radius*outgoing, speed*outgoing)
        for duration, first, last in ((turn, before, after), (straight, after, following)):
            starts.append(period)
            pieces.append(Segment.from_yaml(segment(duration, first, last)))
            period += duration
    phase = turn/2  # closest point on the turn to the first nominal vertex

    def evaluate(time):
        shifted = (time+phase) % period
        i = bisect_right(starts, shifted)-1
        piece = pieces[i]
        return np.array(piece.evaluate((shifted-starts[i])/piece.duration)[:3]).T

    return Cycle(period, evaluate, [(start-phase) % period for start in starts])


def append_fit(rows, duration, evaluate, cuts=()):
    cuts = sorted({0., duration, *cuts})
    # Test/transition boundaries remain exact. An interior analytic knot lying
    # within 20 ms of a boundary cannot form its own Replay segment.
    merged = [0.]
    for cut in cuts[1:-1]:
        if cut-merged[-1] >= MIN_SEGMENT and duration-cut >= MIN_SEGMENT:
            merged.append(cut)
    merged.append(duration)
    for begin, end in zip(merged, merged[1:]):
        span = end-begin
        if span < MIN_SEGMENT-1.e-10:
            raise ValueError('each motion window must last at least 0.02 s')
        steps = max(1, math.ceil(span/KNOT_SPACING))
        times = np.linspace(begin, end, steps+1)
        left = evaluate(float(times[0]))
        for start, stop in zip(times, times[1:]):
            right = evaluate(float(stop))
            rows.append(segment(float(stop-start), left, right))
            left = right


def append_transfer(rows, start, stop, speed_limit, accel_limit):
    distance = math.dist(start, stop)
    if distance < 1.e-9:
        return 0.
    # Rest-to-rest quintic peak factors. Keep headroom for generated samples.
    duration = max(1.0, 1.875*distance/(.9*speed_limit),
                   math.sqrt(5.774*distance/(.9*accel_limit)))
    pieces = math.ceil(duration/299.)
    full = Segment.from_yaml(segment(1., state(start), state(stop)))
    for index in range(pieces):
        states = []
        for u in (index/pieces, (index+1)/pieces):
            sample = np.asarray(full.evaluate(u)[:3]).T
            sample[:,1] /= duration
            sample[:,2] /= duration**2
            states.append(sample)
        rows.append(segment(duration/pieces, *states))
    return duration


def append_time_ramp(rows, cycle, duration, test_time, entering):
    def time_map(t):
        u = t/duration if entering else 1-t/duration
        integral, rate, slope = ramp(u)
        if entering:
            return duration*(integral-.5), rate, slope/duration
        return test_time+duration*(.5-integral), rate, -slope/duration

    def evaluate(t):
        source_time, rate, acceleration = time_map(t)
        value = cycle.at(source_time)
        value[:,2] = value[:,2]*rate**2 + value[:,1]*acceleration
        value[:,1] *= rate
        return value

    cuts = []
    for boundary in cycle.boundaries(time_map(0.)[0], time_map(duration)[0]):
        low, high = 0., duration
        for _ in range(40):
            middle = (low+high)/2
            if time_map(middle)[0] < boundary:
                low = middle
            else:
                high = middle
        cuts.append((low+high)/2)
    append_fit(rows, duration, evaluate, cuts)


def bake(kind, options, height, vmax, amax):
    cycle = BUILDERS[kind](options, height)
    test = positive(options, 'test_s')
    transition = positive(options, 'ramp_s')
    ready = np.array((0.,0.,height))
    travel_speed = min(vmax, options['peak_speed_mps' if kind == 'sine_height' else 'speed_mps'])
    rows = []
    start_ramp = 0. if kind == 'square_stop' else transition
    append_transfer(rows, ready, cycle.at(-start_ramp/2)[:,0], travel_speed, amax)
    if start_ramp:
        append_time_ramp(rows, cycle, start_ramp, 0., entering=True)
    start = math.fsum(row['duration'] for row in rows)
    append_fit(rows, test, cycle.at, cycle.boundaries(0., test))
    end = math.fsum(row['duration'] for row in rows)
    remaining = cycle.time_to_stop(test) if cycle.time_to_stop else math.inf
    source_end = test + transition/2
    if np.linalg.norm(cycle.at(test)[:,1:]) < 1.e-9:
        source_end = test
    elif remaining <= transition/2:
        # If the next stop is already close, finish this leg's planned stop
        # and return without starting another side.
        source_end = test+remaining
        if remaining > MIN_SEGMENT+1.e-8:
            append_fit(rows, remaining, lambda t: cycle.at(test+t),
                       [t-test for t in cycle.boundaries(test, source_end)])
        else:
            rows.append(segment(MIN_SEGMENT+1.e-6, cycle.at(test),
                                state(cycle.at(source_end)[:,0])))
    else:
        append_time_ramp(rows, cycle, transition, test, entering=False)
    append_transfer(rows, cycle.at(source_end)[:,0], ready, travel_speed, amax)
    return rows, dict(test_start_elapsed_s=start, test_stop_elapsed_s=end,
                      test_s=test, period_s=cycle.period)


def generate(parameter_file, output, workspace):
    cfg = yaml.safe_load(parameter_file.read_text())
    height = positive(cfg, 'takeoff_height_m')
    vmax = positive(cfg, 'speed_limit_mps')
    amax = positive(cfg, 'accel_limit_mps2')
    yaw = finite_number(cfg['yaw_enu_deg'])
    fence = tuple(tuple(map(finite_number, bounds)) for bounds in cfg['fence_enu_m'])
    if len(fence) != 3 or any(len(item)!=2 or item[0]>=item[1] for item in fence):
        raise ValueError('expected three ordered ENU fence intervals')
    template = workspace/'src/indoor_nav/config/replay/sitl.yaml'
    report = {}
    output.mkdir(parents=True, exist_ok=True)
    # Validate all four pairs before replacing any generated files.
    documents = {}
    import tempfile
    with tempfile.TemporaryDirectory() as temporary:
        for kind in KINDS:
            rows, timing = bake(kind, cfg[kind], height, vmax, amax)
            data = dict(name=kind, frame='takeoff_enu', basis='power_descending_seconds', segments=rows)
            trajectory_text = yaml.safe_dump(data, sort_keys=False)
            temp_path = Path(temporary)/f'{kind}.yaml'
            temp_path.write_text(trajectory_text)
            traj = Trajectory(temp_path)
            traj.check_flight(height, vmax, amax)
            traj.check_fence((0.,0.,0.), fence)
            if math.dist(traj.end, (0.,0.,height)) > 1.e-6:
                raise ValueError(f'{kind} does not return to the start')
            limits_height = (cfg[kind]['low_m'],cfg[kind]['high_m']) if kind=='sine_height' else (height,height)
            if traj.box[2][0] < limits_height[0]-1.e-6 or traj.box[2][1] > limits_height[1]+1.e-6:
                raise ValueError(f'{kind} exceeds its altitude interval')
            replay = yaml.safe_load(template.read_text())
            replay['trajectory']['file'] = f'{kind}.yaml'
            replay['flight']['takeoff_height'] = height
            replay['heading']['yaw_deg'] = yaw
            replay['limits'].update(fence_enu_m=[list(bounds) for bounds in fence],
                                    speed_mps=vmax, accel_mps2=amax)
            documents[f'{kind}.yaml'] = trajectory_text
            documents[f'{kind}.replay.yaml'] = ('# Offline example. Verify the EKF-origin fence before deployment.\n'
                                                + yaml.safe_dump(replay, sort_keys=False))
            report[kind] = dict(**timing, trajectory_s=traj.duration, segments=len(rows),
                                peak_speed_mps=traj.peak_speed, peak_accel_mps2=traj.peak_accel,
                                bounds_enu_m=traj.box)
    documents['timing.json'] = json.dumps(report, indent=2)+'\n'
    for filename, content in documents.items():
        (output/filename).write_text(content)
    print(documents['timing.json'], end='')


BUILDERS = dict(circle=circle, square_stop=square_stop, square_round=square_round, sine_height=sine_height)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=WORKSPACE)
    parser.add_argument('--parameters', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    examples = args.workspace/EXAMPLES
    parameters = args.parameters or examples/'parameters.yaml'
    output = args.output or examples/'generated'
    sys.path[:0] = [str(args.workspace/'src/indoor_nav/src'), str(args.workspace/'tools')]
    from generate_tilt_replay import segment
    from indoor_nav.replay_polynomial import Segment, Trajectory, finite_number
    try:
        generate(parameters, output, args.workspace)
    except (ValueError, KeyError, OSError, yaml.YAMLError) as exc:
        parser.exit(1, f'Generation failed: {exc}\n')
