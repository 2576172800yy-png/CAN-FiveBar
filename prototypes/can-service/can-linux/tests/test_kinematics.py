import math
import unittest
from canlink.kinematics import Kinematics, circle_intersections, clamp_counts, js_round, validate_path


class KinematicsTests(unittest.TestCase):
    def test_round_and_circle(self):
        self.assertEqual([js_round(x) for x in (-1.5, -0.5, 0.5, 1.5)], [-1, 0, 1, 2])
        self.assertEqual(circle_intersections((0, 0), 5, (8, 0), 5), [(4, 3), (4, -3)])
        self.assertEqual(circle_intersections((0, 0), 1, (2, 0), 1), [(1, 0), (1, 0)])
        self.assertIsNone(circle_intersections((0, 0), 1, (2.000001, 0), 1))
        self.assertIsNone(circle_intersections((0, 0), 1, (0, 0), 1))

    def test_geometry(self):
        k = Kinematics()
        a, b = k.inverse((0, 0))
        self.assertAlmostEqual(a, math.degrees(math.acos(-17.0 / 32)))
        self.assertAlmostEqual(b, math.degrees(math.acos(17.0 / 32)))
        angles = k.inverse((0, 5))
        upper, lower = k.forward(angles, 'upper'), k.forward(angles, 'lower')
        self.assertAlmostEqual(upper[0], 0)
        self.assertAlmostEqual(upper[1], 5)
        self.assertLess(lower[1], upper[1])
        self.assertEqual(k.forward(angles, 0), upper)
        self.assertEqual(k.forward(angles, 1), lower)
        with self.assertRaises(ValueError):
            Kinematics(spacing=30).forward((0, 0))
        with self.assertRaises(ValueError):
            k.forward((0, 180))

    def test_counts(self):
        k = Kinematics(zero_a=90, zero_b=90, sign_b=-1, origin_counts=(10, -10))
        self.assertEqual(k.angles_to_counts((90, 90)), (10, -10))
        self.assertEqual(k.counts_to_angles((10, -10)), (90, 90))
        self.assertEqual(clamp_counts((2000, -2000)), (1716, -1716))
        with self.assertRaises(ValueError):
            Kinematics().angles_to_counts(Kinematics().inverse((0, 5)))
        with self.assertRaises(ValueError):
            k.angles_to_counts((271, 90))

    def test_count_boundaries_and_quantization(self):
        k = Kinematics()
        self.assertEqual(k.angles_to_counts((-270, 90)), (-1716, 1716))
        self.assertEqual(k.counts_to_angles((-1716, 1716)), (-270, 90))
        for counts in ((-1717, 0), (0, 1717)):
            with self.assertRaises(ValueError):
                k.counts_to_angles(counts)
        calibrated = Kinematics(zero_a=0, zero_b=0, sign_b=-1)
        for original in ((-10, 10), (45, -45), (100.125, 35.75)):
            restored = calibrated.counts_to_angles(calibrated.angles_to_counts(original))
            for expected, actual in zip(original, restored):
                self.assertLessEqual(abs(expected - actual), 180.0 / 3432 + 1e-12)

    def test_forward_inverse_in_both_tip_branches(self):
        k = Kinematics()
        for point in ((0, 0), (0, 5), (-1.5, 4), (1.5, 5.5)):
            angles = k.inverse(point)
            choices = (k.forward(angles, 'upper'), k.forward(angles, 'lower'))
            self.assertLess(min(math.hypot(p[0] - point[0], p[1] - point[1])
                                for p in choices), 1e-10)

    def test_invalid(self):
        for kwargs in ({'spacing': 0}, {'upper': -1}, {'fore': float('nan')},
                       {'zero_a': float('inf')}, {'sign_a': 0},
                       {'origin_counts': (0.5, 0)}, {'counts_per_rev': 0}):
            with self.assertRaises(ValueError):
                Kinematics(**kwargs)
        k = Kinematics()
        for point in ((100, 100), (float('nan'), 0), (-4, 0)):
            with self.assertRaises(ValueError):
                k.inverse(point)
        with self.assertRaises(ValueError):
            k.forward((0, 0), 'bad')

    def test_validate(self):
        self.assertEqual(validate_path([(0, 0), (40, -40)], initial=(0, 0)), [(0, 0), (40, -40)])
        for path, initial in (([], None), ([(1717, 0)], None), ([(41, 0)], (0, 0)),
                              ([(0, 0), (0, 41)], None), ([(0, 0)] * 257, None),
                              ([(0.5, 0)], None), ([(0, 0)], (1717, 0))):
            with self.assertRaises(ValueError):
                validate_path(path, initial)
        self.assertEqual(len(validate_path([(0, 0)] * 256)), 256)

    def test_interpolation(self):
        k = Kinematics(zero_a=90, zero_b=90)
        path = k.make_path([(0, 5), (0.3, 5)])
        self.assertEqual(len(path), 3)
        for actual, point in zip(path, ((0, 5), (0.15, 5), (0.3, 5))):
            self.assertEqual(actual, k.angles_to_counts(k.inverse(point)))
        for points in ([(0, 5)], [(0, 5), (40, 5)]):
            with self.assertRaises(ValueError):
                k.make_path(points)
        with self.assertRaises(ValueError):
            Kinematics().make_path([(0, 5), (0.1, 5)])


if __name__ == '__main__':
    unittest.main()


