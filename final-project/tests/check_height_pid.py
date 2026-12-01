"""Local checks for the host ball-height PID; no hardware is needed."""
import unittest
from tune_ball_hover import HeightPID, ball_distance, read_calibration


class HeightPIDChecks(unittest.TestCase):
    def test_calibration_points(self):
        points = read_calibration()
        for adc, distance in points:
            self.assertAlmostEqual(ball_distance(adc, points), distance)

    def test_low_ball_requests_more_speed(self):
        pid = HeightPID(ki=0, kd=0)
        self.assertGreater(pid.update(565, 403, 0.1), pid.hover)
        self.assertLess(pid.update(239, 403, 0.1), pid.hover)

    def test_derivative_opposes_motion(self):
        pid = HeightPID(kp=0, ki=0)
        pid.update(500, 403, 0.1)
        self.assertLess(pid.update(480, 403, 0.1), pid.hover)
        pid = HeightPID(kp=0, ki=0)
        pid.update(400, 403, 0.1)
        self.assertGreater(pid.update(420, 403, 0.1), pid.hover)

    def test_setpoint_does_not_kick_derivative(self):
        pid = HeightPID()
        pid.update(403, 403, 0.1)
        pid.update(403, 239, 0.1)
        self.assertEqual(pid.d, 0)

    def test_integral_waits_for_fan_and_stops_at_limit(self):
        pid = HeightPID(kp=10, kd=0)
        for _ in range(100):
            pid.update(800, 239, 0.1, False)
        self.assertEqual(pid.integral, 0)
        for _ in range(100):
            self.assertEqual(pid.update(800, 239, 0.1), pid.maximum)
        self.assertEqual(pid.integral, 0)

    def test_integral_learns_static_error(self):
        pid = HeightPID(kp=0, kd=0)
        for _ in range(100):
            pid.update(423, 403, 0.1)
        self.assertGreater(pid.integral, 0)

    def test_output_bounded_with_noisy_sensor(self):
        pid = HeightPID()
        points = read_calibration()
        for adc in [1250, 1400, 2390, 2200, 3000, 2300] * 100:
            output = pid.update(ball_distance(adc, points), 239, 0.1)
            self.assertTrue(pid.minimum <= output <= pid.maximum)
        with self.assertRaises(ValueError):
            pid.update(403, 403, 0)

    def test_slow_increase_without_delaying_reduction(self):
        pid = HeightPID(rise_rate=10, kp=1, kd=0)
        previous = pid.output
        for _ in range(20):
            pid.update(800, 239, 0.1)
            self.assertLessEqual(pid.output - previous, 1.000001)
            previous = pid.output
        self.assertEqual(pid.integral, 0)
        pid.update(100, 239, 0.1)
        self.assertLess(pid.output, previous - 20)

    def test_hover_curve_and_integral_zone(self):
        pid = HeightPID(hover_curve=[(565, 4610), (403, 4224), (239, 4000)],
                        integral_zone=60, kp=0, kd=0)
        for distance, expected in [(800, 4610), (565, 4610), (403, 4224), (239, 4000), (200, 4000)]:
            pid.update(distance, 239, 0.1, False)
            self.assertAlmostEqual(pid.hover, expected)
        for _ in range(100):
            pid.update(800, 239, 0.1)
        self.assertEqual(pid.integral, 0)
        pid.update(259, 239, 0.1)
        self.assertGreater(pid.integral, 0)


if __name__ == '__main__':
    unittest.main()
