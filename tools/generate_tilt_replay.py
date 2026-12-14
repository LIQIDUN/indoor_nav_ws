#!/usr/bin/env python3
"""Generate precomputed GEO-style quintics and inspect a saved trajectory."""
import argparse
from math import cos, pi, sin
from pathlib import Path

import numpy as np
import yaml

from indoor_nav.replay_polynomial import AXES, Trajectory


def segment(duration, begin, end):
    coefficients = {}
    for axis, (p, v, a), (q, w, b) in zip(AXES, begin, end):
        # Quintic Hermite boundary solution using dimensionless interval length.
        c0, c1, c2 = p, duration*v, .5*duration**2*a
        dp, dv, da = q-c0-c1-c2, duration*w-c1-2*c2, duration**2*b-2*c2
        normalized = [c0, c1, c2, 10*dp-4*dv+.5*da,
                      -15*dp+7*dv-da, 6*dp-3*dv+.5*da]
        coefficients[axis] = [float(c/duration**i) for i, c in reversed(list(enumerate(normalized)))]
    return {'duration': duration, 'coefficients': coefficients}


def stationary(east, north, height):
    return [(east, 0, 0), (north, 0, 0), (height, 0, 0)]


def circle_knot(u, height, total=14., radius=.45):
    theta = 2*pi*(10*u**3-15*u**4+6*u**5)
    rate = 2*pi*(30*u**2-60*u**3+30*u**4)/total
    accel = 2*pi*(60*u-180*u**2+120*u**3)/total**2
    return [(radius*(1-cos(theta)), radius*sin(theta)*rate,
             radius*(cos(theta)*rate**2+sin(theta)*accel)),
            (radius*sin(theta), radius*cos(theta)*rate, radius*(-sin(theta)*rate**2+cos(theta)*accel)),
            (height, 0, 0)]


def generate(directory, height):
    origin = stationary(0, 0, height)
    path = [origin, stationary(0, .55, height), stationary(.5, .55, height),
            stationary(.5, 0, height), origin]
    examples = {
        'hover': [segment(5., origin, origin)],
        'line': [segment(5., origin, stationary(0, 1.3, height))],
        'segments': [segment(3., a, b) for a, b in zip(path[:2], path[1:3])],
        'closed': [segment(3., a, b) for a, b in zip(path, path[1:])],
        'circle': [segment(14./8, circle_knot(i/8, height), circle_knot((i+1)/8, height))
                   for i in range(8)],
    }
    directory.mkdir(parents=True, exist_ok=True)
    for name, segments in examples.items():
        data = {'name': name, 'frame': 'takeoff_enu', 'basis': 'power_descending_seconds', 'segments': segments}
        filename = directory / f'{name}.yaml'
        filename.write_text(yaml.safe_dump(data, sort_keys=False))
        trajectory = Trajectory(filename)
        print(f'{name}: {trajectory.duration:.2f}s, Vmax={trajectory.peak_speed:.4f}, Amax={trajectory.peak_accel:.4f}')


def plot(path, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    traj = Trajectory(path)
    times = np.linspace(0, traj.duration, 501)
    values = np.array([traj.at(float(t))[1] for t in times])
    fig, panels = plt.subplots(2, 2, figsize=(9, 6), constrained_layout=True)
    fig.suptitle(f'{traj.name} · {traj.duration:.2f} s')
    panels[0, 0].plot(values[:, 0, 0], values[:, 0, 1])
    panels[0, 0].set(xlabel='East (m)', ylabel='North (m)', aspect='equal')
    for panel, i, unit in zip((panels[0, 1], *panels[1]), range(3), ('m', 'm/s', 'm/s²')):
        panel.plot(times, values[:, i])
        panel.set(xlabel='Time (s)', ylabel=unit)
        panel.legend(AXES)
    fig.savefig(output, dpi=160)
    print(f'start {traj.start}, end {traj.end}, maximum speed {traj.peak_speed:.4f} m/s, '
          f'maximum acceleration {traj.peak_accel:.4f} m/s²')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--generate', type=Path)
    group.add_argument('--inspect', type=Path)
    parser.add_argument('--height', type=float, default=2.0)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    if args.generate:
        generate(args.generate, args.height)
    else:
        if not args.plot:
            parser.error('--inspect requires --plot')
        plot(args.inspect, args.plot)
