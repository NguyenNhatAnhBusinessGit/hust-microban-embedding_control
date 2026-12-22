"""The starter package can be imported without a board, serial port or simulator."""

import importlib
import unittest


class TestPackage(unittest.TestCase):
    def test_offline_imports(self) -> None:
        for name in ("config", "protocol", "transport", "bus", "servo", "telemetry", "controller"):
            with self.subTest(module=name):
                self.assertIsNotNone(importlib.import_module(f"microban_control.{name}"))
