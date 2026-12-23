
import unittest

from pid_controller import PIDController


class TestPIDController(unittest.TestCase):

    def test_pid_output_within_limits(self):
        pid = PIDController(
            kp=2.0,
            ki=0.5,
            kd=0.1,
            output_min=0.0,
            output_max=100.0
        )

        output = pid.compute(100.0, 80.0, 0.1)

        self.assertGreaterEqual(output, 0.0)
        self.assertLessEqual(output, 100.0)

    def test_anti_windup_prevents_integral_growth(self):
        pid = PIDController(
            kp=2.0,
            ki=0.5,
            kd=0.1,
            output_min=0.0,
            output_max=100.0
        )

        for _ in range(10):
            pid.compute(1000.0, 0.0, 0.1)

        self.assertEqual(pid.integral, 0.0)


if __name__ == "__main__":
    unittest.main()
