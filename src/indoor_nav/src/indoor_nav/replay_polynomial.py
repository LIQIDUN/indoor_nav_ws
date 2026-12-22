"""Piecewise GEO-style descending powers in segment-local seconds, relative ENU."""
from bisect import bisect_right
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial
import yaml

AXES = ('east', 'north', 'up')
ZERO = (0., 0., 0.)
CONTINUITY_TOL = 1.e-6


def finite_number(value):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError('expected a finite number')
    return float(value)


def enu_ned(vector):
    east, north, up = vector
    return north, east, -up


def extrema(poly):
    points = [0., 1.]
    for root in poly.deriv().roots():
        if abs(root.imag) <= 1.e-7 and 0. < root.real < 1.:
            points.append(root.real)
    values = poly(np.asarray(points))
    if not np.all(np.isfinite(values)):
        raise ValueError('nonfinite polynomial extrema')
    return float(min(values)), float(max(values))


@dataclass(frozen=True)
class Segment:
    duration: float
    derivatives: tuple

    @classmethod
    def from_yaml(cls, row):
        duration = finite_number(row['duration'])
        if duration < .02 or duration > 300.:
            raise ValueError('each segment must last 0.02 to 300 seconds')
        axes = []
        for axis in AXES:
            raw = row['coefficients'][axis]
            if not isinstance(raw, list) or not 1 <= len(raw) <= 8:
                raise ValueError(f'{axis}: expected 1–8 GEO polynomial coefficients')
            # Polynomial evaluates at normalized u. Time derivatives are in SI seconds.
            coeffs = [finite_number(c) * duration**i for i, c in enumerate(reversed(raw))]
            if sum(abs(c) for c in coeffs) > 1.e6:
                raise ValueError('ill-scaled polynomial coefficients')
            axes.append(Polynomial(coeffs))
        return cls.from_normalized(duration, axes)

    @classmethod
    def from_normalized(cls, duration, axes):
        return cls(duration, tuple(tuple(p.deriv(k) / duration**k for p in axes) for k in range(5)))

    def evaluate(self, u):
        return tuple(tuple(float(p(u)) for p in derivative) for derivative in self.derivatives)


class Trajectory:
    def __init__(self, path):
        with Path(path).open() as stream:
            data = yaml.safe_load(stream)
        if data['frame'] != 'takeoff_enu' or data['basis'] != 'power_descending_seconds':
            raise ValueError('expected takeoff_enu and power_descending_seconds')
        self._initialize(str(data['name']), tuple(Segment.from_yaml(row) for row in data['segments']))

    def _initialize(self, name, segments):
        self.name = name
        self.segments = segments
        if not self.segments:
            raise ValueError('trajectory has no segments')
        self.ends = tuple(np.cumsum([s.duration for s in self.segments]))
        self.duration = float(self.ends[-1])
        self.start = self.segments[0].evaluate(0.)[0]
        self.end = self.segments[-1].evaluate(1.)[0]
        if max(abs(self.start[0]), abs(self.start[1])) > CONTINUITY_TOL or self.start[2] <= 0.:
            raise ValueError('start must be directly above the ground origin')
        boundaries = [(self.segments[0].evaluate(0.)[1:3], (ZERO, ZERO)),
                      (self.segments[-1].evaluate(1.)[1:3], (ZERO, ZERO))]
        boundaries.extend((a.evaluate(1.)[:3], b.evaluate(0.)[:3])
                          for a, b in zip(self.segments, self.segments[1:]))
        for left, right in boundaries:
            if not np.allclose(left, right, atol=CONTINUITY_TOL, rtol=0.):
                raise ValueError('position, velocity and acceleration must be C2 with stationary endpoints')
        for segment in self.segments:
            for derivative in segment.derivatives:
                for p in derivative:
                    if sum(abs(c) for c in p.coef) >= np.finfo(np.float32).max:
                        raise ValueError('derivative does not fit the MAVLink representation')
        self.box = tuple((min(b[0] for b in bounds), max(b[1] for b in bounds)) for bounds in
                         (tuple(extrema(s.derivatives[0][axis]) for s in self.segments) for axis in range(3)))
        self.peak_speed = self.peak_norm(1)
        self.peak_accel = self.peak_norm(2)

    def peak_norm(self, order):
        return max(max(0., extrema(sum(p*p for p in segment.derivatives[order]))[1])**.5
                   for segment in self.segments)

    def at(self, elapsed):
        elapsed = min(self.duration, max(0., finite_number(elapsed)))
        index = min(bisect_right(self.ends, elapsed), len(self.segments) - 1)
        segment = self.segments[index]
        beginning = self.ends[index - 1] if index else 0.
        return index, segment.evaluate(min(1., (elapsed - beginning)/segment.duration))

    def check_flight(self, takeoff, speed, accel):
        if not .0 < takeoff or abs(takeoff - self.start[2]) > CONTINUITY_TOL:
            raise ValueError('takeoff_height must match trajectory start Up from the ground')
        if self.peak_speed > speed or self.peak_accel > accel:
            raise ValueError('trajectory exceeds speed or acceleration limits')

    def check_fence(self, ground_enu, fence):
        for offset, (low, high), (allowed_low, allowed_high) in zip(ground_enu, self.box, fence):
            if low + offset < allowed_low or high + offset > allowed_high:
                raise ValueError('translated full trajectory exceeds the fixed ENU fence')
