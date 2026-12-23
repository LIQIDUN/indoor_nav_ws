"""Phase II Full3D reference loading and evaluation for Indoor Nav Replay."""
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial

from indoor_nav.replay_polynomial import CONTINUITY_TOL, Segment, Trajectory, enu_ned, extrema, finite_number


def flight_identity(trajectory):
    fields = ('cp_position_m', 'cp_tilt_rad', 'durations_s', 'yaw_rad')
    payload = json.dumps([trajectory[key] for key in fields], separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(payload.encode()).hexdigest()


def bernstein(controls):
    """Express a Bernstein curve in normalized power basis without fitting."""
    u = Polynomial([0., 1.])
    degree = len(controls) - 1
    return sum(finite_number(value) * math.comb(degree, i) * u**i * (1. - u)**(degree-i)
               for i, value in enumerate(controls))


def full3d_head(acceleration, jerk, snap, tilt, yaw, gravity):
    """AM body-forward direction and two time derivatives, expressed in NED."""
    def cross(a, b):
        return (np.cross(a[0], b[0]), np.cross(a[1], b[0]) + np.cross(a[0], b[1]),
                np.cross(a[2], b[0]) + 2*np.cross(a[1], b[1]) + np.cross(a[0], b[2]))

    def unit(values):
        vector, rate, accel = values
        norm = np.linalg.norm(vector)
        if not np.isfinite(norm) or norm <= 1.e-12:
            raise ValueError('singular Full3D direction')
        norm_rate = np.dot(vector, rate) / norm
        norm_accel = (np.dot(rate, rate) + np.dot(vector, accel) - norm_rate**2) / norm
        return (vector/norm, rate/norm - vector*norm_rate/norm**2,
                accel/norm - 2*rate*norm_rate/norm**2 - vector*norm_accel/norm**2
                + 2*vector*norm_rate**2/norm**3)

    z = unit((np.asarray(acceleration) + [0., 0., gravity], np.asarray(jerk), np.asarray(snap)))
    heading = (np.array([math.cos(yaw), math.sin(yaw), 0.]), np.zeros(3), np.zeros(3))
    x = cross(unit(cross(z, heading)), z)
    beta, rate, accel = tilt
    c, s = math.cos(beta), math.sin(beta)
    dc, ds = -s*rate, c*rate
    ddc, dds = -c*rate**2 - s*accel, -s*rate**2 + c*accel
    return tuple(enu_ned(vector) for vector in (
        x[0]*c - z[0]*s,
        x[1]*c + x[0]*dc - z[1]*s - z[0]*ds,
        x[2]*c + 2*x[1]*dc + x[0]*ddc - z[2]*s - 2*z[1]*ds - z[0]*dds,
    ))


class AMTrajectory(Trajectory):
    def __init__(self, path, takeoff_height):
        path = Path(path)
        with path.open() as stream:
            document = json.load(stream)
        if not isinstance(document, dict):
            raise ValueError('expected an AM trajectory JSON object')
        if document.get('schema') == 'am.phase2.playback.v1':
            trajectory = document['trajectory']
            if (trajectory['frame'] != 'planning_enu' or trajectory['hb_model'] != 'full3d'
                    or trajectory['tilt_convention'] != 'body_rotation_full3d_code'):
                raise ValueError('expected a planning_enu Full3D AM Playback trajectory')
            gravity = document['certificate_problem']['gravity_mps2']
        elif 'schema' not in document and 'supervisor' in document:
            supervisor = document['supervisor']
            result = supervisor['result']
            if not all(value is True for value in (supervisor['ok'], result['solver_success'],
                                                   result['within_budget'], result['common']['passed'])):
                raise ValueError('AM raw trajectory did not pass the recorded common acceptance')
            trajectory = result['parent_trajectory']
            problems = [event['values']['problem'] for event in result['experiment_observation']
                        if event['kind'] == 'phase2.effective']
            if len(problems) != 1 or problems[0]['hb_model'] != 'full3d':
                raise ValueError('expected a single Full3D problem in the AM raw record')
            gravity = problems[0]['gravity_mps2']
        else:
            raise ValueError('expected AM Playback v1 or a five-method raw experiment record')

        self.identity = flight_identity(trajectory)
        self.yaw = finite_number(trajectory['yaw_rad'])
        self.gravity = finite_number(gravity)
        if self.gravity <= 0.:
            raise ValueError('AM gravity must be positive')
        times = trajectory['durations_s']
        positions, tilts = trajectory['cp_position_m'], trajectory['cp_tilt_rad']
        if not (0 < len(times) == len(positions) == len(tilts)):
            raise ValueError('inconsistent AM position, tilt and duration segment counts')
        if trajectory['segment_planar_flags'] not in ([], [False]*len(times)):
            raise ValueError('expected general-3D AM segments')
        if (any(len(points) != 8 or any(len(point) != 3 for point in points) for points in positions)
                or any(len(angles) != 6 for angles in tilts)):
            raise ValueError('expected degree-seven XYZ and degree-five tilt control points')
        original_start = tuple(map(finite_number, positions[0][0]))
        self.offset = tuple(target - origin for target, origin in
                            zip((0., 0., takeoff_height), original_start))
        segments, tilt_segments = [], []
        for duration, points, angles in zip(times, positions, tilts):
            duration = finite_number(duration)
            if not .02 <= duration <= 300.:
                raise ValueError('each segment must last 0.02 to 300 seconds')
            axes = [bernstein(axis) + offset for axis, offset in zip(zip(*points), self.offset)]
            segments.append(Segment.from_normalized(duration, axes))
            angle = bernstein(angles)
            tilt_segments.append(tuple(angle.deriv(k) / duration**k for k in range(3)))
        self._initialize(path.name, tuple(segments))
        self.tilts = tuple(tilt_segments)
        self.check_endpoints()

    def check_endpoints(self):
        start, end = self.tilts[0], self.tilts[-1]
        if (not np.allclose([p(0.) for p in start], 0., atol=CONTINUITY_TOL, rtol=0.)
                or not np.allclose([p(1.) for p in end[1:]], 0., atol=CONTINUITY_TOL, rtol=0.)):
            raise ValueError('AM replay requires zero initial tilt and stationary tilt endpoints')
        for left, right in zip(self.tilts, self.tilts[1:]):
            if not np.allclose([p(1.) for p in left], [p(0.) for p in right],
                               atol=CONTINUITY_TOL, rtol=0.):
                raise ValueError('AM tilt must be C2 continuous')
        for segment, u in ((self.segments[0], 0.), (self.segments[-1], 1.)):
            if not np.allclose(segment.evaluate(u)[3], 0., atol=CONTINUITY_TOL, rtol=0.):
                raise ValueError('AM position jerk must be zero at the hold boundaries')
        for left, right in zip(self.segments, self.segments[1:]):
            if not np.allclose(left.evaluate(1.)[3], right.evaluate(0.)[3], atol=CONTINUITY_TOL, rtol=0.):
                raise ValueError('AM position must be C3 continuous')

    def check_tilt_limits(self, angle_deg, rate_deg_s, accel_deg_s2):
        limits = tuple(map(math.radians, (angle_deg, rate_deg_s, accel_deg_s2)))
        if angle_deg > 25.:
            raise ValueError('QuadTilt Mode 33 requires tilt_max_deg <= 25')
        for segment in self.tilts:
            for order, (poly, limit) in enumerate(zip(segment, limits)):
                low, high = extrema(poly)
                upper = limit if order else 0.
                if low < -limit - CONTINUITY_TOL or high > upper + CONTINUITY_TOL:
                    raise ValueError('AM trajectory exceeds signed tilt or tilt derivative limits')

    def tilt_at(self, index, elapsed):
        beginning = self.ends[index - 1] if index else 0.
        u = min(1., max(0., (elapsed - beginning) / self.segments[index].duration))
        return tuple(float(poly(u)) for poly in self.tilts[index])

    def head_at(self, state, tilt):
        return full3d_head(*state[2:5], tilt, self.yaw, self.gravity)
