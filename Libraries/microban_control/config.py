"""Keep calibration local to one servo, even when a preset is shared."""

from dataclasses import dataclass
from typing import Literal

from .profiles import PRACTICE, ActuatorProfile, EncoderProfile, integer, named, require_instance


@dataclass(frozen=True, slots=True)
class ServoConfig:
    servo_id: int
    zero_ticks: int = 2048
    direction: Literal[-1, 1] = 1
    name: str | None = None
    profile: ActuatorProfile = PRACTICE

    @property
    def encoder(self) -> EncoderProfile:
        return EncoderProfile(4096, self.zero_ticks, self.direction)

    def __post_init__(self) -> None:
        integer(self.servo_id, 0, 253)
        if self.name is not None:
            named(self.name)
        require_instance(self.profile, ActuatorProfile)
        enc = self.encoder
        limits = self.profile.limit_profile
        bounds = sorted((enc.angle(0), enc.angle(4095)))
        if limits.min_deg < bounds[0] or limits.max_deg > bounds[1]:
            raise ValueError("Joint limits exceed the calibrated single-turn range")
