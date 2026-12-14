"""Safety/format regressions that the live test cannot isolate."""
from pathlib import Path
import math

import tempfile
import unittest

import numpy as np
import yaml

from indoor_nav.replay_polynomial import Trajectory, enu_ned

CONFIG = Path(__file__).resolve().parents[1] / 'src/indoor_nav/config/replay'


class PolynomialReplayTest(unittest.TestCase):
    def test_reference_and_boundaries(self):
        line = Trajectory(CONFIG / 'line.yaml')
        assert line.duration == 5.
        self.assertAlmostEqual(line.peak_speed, .4875)
        self.assertAlmostEqual(line.peak_accel, .30022214)
        _, values = line.at(2.5)
        p, v, a, jerk, snap = values
        np.testing.assert_allclose(p, (0., .65, 2.), atol=1.e-8)
        np.testing.assert_allclose(v, (0., .4875, 0.), atol=1.e-8)
        np.testing.assert_allclose(a, (0., 0., 0.), atol=1.e-8)
        np.testing.assert_allclose(jerk, (0., -.312, 0.), atol=1.e-8)
        np.testing.assert_allclose(snap, (0., 0., 0.), atol=1.e-8)
        assert enu_ned((1,2,3)) == (2,1,-3)
        for name in ('hover','line','segments','closed','circle'):
            trajectory = Trajectory(CONFIG / f'{name}.yaml')
            trajectory.check_flight(2., .65, .65)
            trajectory.check_fence((0., 0., 0.), [(-2., 2.), (-2., 2.8), (.25, 2.45)])
            for beginning in trajectory.ends[:-1]:
                left_i, left = trajectory.at(float(beginning)-1.e-8)
                right_i, right = trajectory.at(float(beginning))
                assert right_i == left_i + 1
                for x,y in zip(left[:3], right[:3]):
                    np.testing.assert_allclose(x, y, atol=1.e-7)


    def test_flight_preflight_does_not_only_check_endpoints(self):
        circle = Trajectory(CONFIG / 'circle.yaml')
        assert math.dist(circle.start, circle.end) < 1.e-8
        with self.assertRaisesRegex(ValueError, 'fence'):
            circle.check_fence((0,0,0), [(-.15,.15), (-1,1), (.5,2.2)])
        with self.assertRaisesRegex(ValueError, 'speed'):
            circle.check_flight(2., .1, .65)
        with self.assertRaisesRegex(ValueError, 'takeoff_height'):
            circle.check_flight(1., .65, .65)


    def test_invalid_trajectory_file(self):
        doc = yaml.safe_load((CONFIG / 'closed.yaml').read_text())
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        path = Path(temporary.name) / 'bad.yaml'
        doc['segments'][1]['coefficients']['east'][-1] += .1
        path.write_text(yaml.safe_dump(doc))
        with self.assertRaisesRegex(ValueError, 'C2'):
            Trajectory(path)
        doc['segments'][1]['coefficients']['east'][0] = float('nan')
        path.write_text(yaml.safe_dump(doc))
        with self.assertRaisesRegex(ValueError, 'finite'):
            Trajectory(path)
