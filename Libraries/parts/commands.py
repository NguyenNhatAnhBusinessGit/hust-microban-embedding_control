"""Validate a coordinated request before staging it through the existing actuators."""

from microban_control import STS3215


def move(*targets: tuple[STS3215, float]) -> None:
    for motor, angle in targets:
        motor.validate_target(angle)
    for motor, angle in targets:
        motor.move_to_position(angle)
