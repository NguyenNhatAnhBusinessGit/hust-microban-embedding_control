"""Keep calibration local to one servo, even when a preset is shared."""

from dataclasses import dataclass
from math import ceil, floor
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

    def goal_ticks(self, angle_deg: float) -> int:
        """The encoder tick sent for a target. Round inward at the two joint limits."""
        enc, limits = self.encoder, self.profile.limit_profile
        ends = sorted(
            enc.zero_ticks + angle * enc.direction * enc.ticks_per_turn / 360
            for angle in (limits.min_deg, limits.max_deg)
        )
        lo, hi = ceil(ends[0]), floor(ends[1])
        if hi < lo:
            raise ValueError("No encoder tick inside these limits")
        return min(hi, max(lo, enc.ticks(angle_deg)))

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
