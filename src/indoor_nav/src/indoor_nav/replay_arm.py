"""Accepted AM joint operation, evaluated in stage-local physical seconds."""
from bisect import bisect_right
import json
import math

import numpy as np

from indoor_nav.replay_polynomial import finite_number


class ArmOperation:
    def __init__(self, path, flight):
        data = json.loads(path.read_text())
        if data['schema'] != 'indoor_nav.am_arm.v1':
            raise ValueError('unsupported arm operation schema')
        if (flight.identity not in data['flight_identities'].values()
                or data['flight_duration_s'] != flight.duration):
            raise ValueError('arm operation is bound to a different flight')
        trajectory = data['trajectory']
        if trajectory['validation']['passed'] is not True:
            raise ValueError('arm operation failed AM validation')
        self.joints = tuple(data['joint_order'])
        if self.joints != ('joint_2', 'joint_3', 'joint_4'):
            raise ValueError('unexpected AM joint order')
        self.durations = tuple(map(finite_number, trajectory['durations']))
        if len(self.durations) != 3 or min(self.durations) <= 0.:
            raise ValueError('expected positive deploy, dwell and retract durations')
        self.ends = tuple(np.cumsum(self.durations))
        self.duration = float(self.ends[-1])
        self.stow = tuple(map(finite_number, trajectory['q_start']))
        self.coefficients = np.asarray([trajectory[k] for k in ('q1', 'q2', 'q3')], dtype=float)
        if (len(self.stow) != 3 or self.coefficients.shape != (3, 3, 6)
                or not np.all(np.isfinite(self.coefficients))):
            raise ValueError('invalid AM joint coefficients')
        if not (np.allclose(self.at(0.), self.stow, atol=1e-6, rtol=0.)
                and np.allclose(self.at(self.duration), self.stow, atol=1e-6, rtol=0.)):
            raise ValueError('arm operation does not start and end stowed')
        self.channels = tuple(data['channels'])
        if self.channels != (8, 9, 10):
            raise ValueError('unexpected QuadTilt SITL arm channels')
        pwm = data['pwm']
        self.neutral = finite_number(pwm['pwm_neutral_us'])
        span = finite_number(pwm['pwm_span_deg'])
        delta = finite_number(pwm['pwm_delta_us'])
        if span <= 0. or delta <= 0.:
            raise ValueError('invalid SITL PWM mapping')
        self.scale = delta / span

    def at(self, elapsed):
        elapsed = max(0., min(self.duration, elapsed))
        index = min(2, bisect_right(self.ends, elapsed))
        start = self.ends[index-1] if index else 0.
        return tuple(map(float, np.polynomial.polynomial.polyval(
            elapsed-start, self.coefficients[:, index, :].T)))

    def pwm(self, angles):
        values = tuple(int(self.neutral + self.scale * math.degrees(q)) for q in angles)
        if any(not 1000 <= value <= 2000 for value in values):
            raise ValueError('AM joint reference exceeds the SITL PWM range')
        return tuple(zip(self.channels, values))

class ArmStow:
    """Rest-to-rest quintic with a 15 degrees/s bound on every joint."""

    def __init__(self, initial, stow):
        self.initial = initial
        self.stow = stow
        self.delta = tuple(target - origin for origin, target in zip(initial, stow))
        # The maximum derivative of 10u³ - 15u⁴ + 6u⁵ on [0, 1] is 15/8.
        self.duration = max(map(abs, self.delta)) * (15. / 8.) / math.radians(15.)

    def at(self, elapsed):
        if elapsed >= self.duration:
            return self.stow
        u = max(0., elapsed) / self.duration
        blend = u**3 * (10. + u * (-15. + 6. * u))
        return tuple(origin + delta * blend for origin, delta in zip(self.initial, self.delta))
