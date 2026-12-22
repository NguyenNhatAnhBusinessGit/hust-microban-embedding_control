"""Reference calibration contract from the original exercise."""

import unittest
from dataclasses import is_dataclass

from microban_control import config


class TestServoConfig(unittest.TestCase):
    def test_first_servo(self) -> None:
        first = config.ServoConfig(servo_id=1)
        self.assertTrue(is_dataclass(first))
        self.assertEqual((first.servo_id, first.zero_ticks, first.direction), (1, 2048, 1))

    def test_independent_calibration(self) -> None:
        first = config.ServoConfig(servo_id=1)
        second = config.ServoConfig(servo_id=2, zero_ticks=2050, direction=-1)
        self.assertEqual((second.servo_id, second.zero_ticks, second.direction), (2, 2050, -1))
        self.assertEqual((first.zero_ticks, first.direction), (2048, 1))
