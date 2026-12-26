"""Immutable policy and model data. All angles use joint-frame degrees."""

from __future__ import annotations

from dataclasses import dataclass
from math import degrees, isfinite
from typing import Literal

from equations import CalibrationProfile

Vec3 = tuple[float, float, float]


def require_instance(value: object, expected: type[object]) -> None:
    """Validate profiles supplied by code which may not run a type checker."""
    if not isinstance(value, expected):
        raise TypeError(f"Expected {expected.__name__}")


def finite(*values: object) -> None:
    if any(
        isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) for v in values
    ):
        raise ValueError("Expected finite numeric values")


def positive(*values: float) -> None:
    finite(*values)
    if any(v <= 0 for v in values):
        raise ValueError("Expected positive values")


def integer(value: int, lo: int, hi: int) -> None:
    if type(value) is not int or not lo <= value <= hi:
        raise ValueError(f"Expected integer in [{lo}, {hi}]")


def named(value: object) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("A name is required")


def vector(v: Vec3) -> None:
    if type(v) is not tuple or len(v) != 3:
        raise ValueError("Expected a tuple with x, y and z")
    finite(*v)


@dataclass(frozen=True, slots=True)
class MotorSpec:
    name: str
    nominal_voltage_v: float
    rated_torque_nm: float
    stall_torque_nm: float
    stall_current_a: float
    no_load_speed_deg_s: float

    def __post_init__(self) -> None:
        named(self.name)
        positive(
            self.nominal_voltage_v,
            self.rated_torque_nm,
            self.stall_torque_nm,
            self.stall_current_a,
            self.no_load_speed_deg_s,
        )
        if self.stall_torque_nm < self.rated_torque_nm:
            raise ValueError("Stall torque below rated torque")


C018 = MotorSpec("ST-3215-C018", 12.0, 0.980665, 2.941995, 2.7, 60 / 0.222)


@dataclass(frozen=True, slots=True)
class PIDProfile:
    """Host-side experiment gains, independent of the servo firmware."""

    name: str
    kp: float
    ki: float
    kd: float

    def __post_init__(self) -> None:
        named(self.name)
        finite(self.kp, self.ki, self.kd)
        if min(self.kp, self.ki, self.kd) < 0:
            raise ValueError("Use nonnegative PID gains")


@dataclass(frozen=True, slots=True)
class ActuatorLimitProfile:
    """Inclusive joint limits in degrees."""

    name: str
    min_value: float
    max_value: float

    def __post_init__(self) -> None:
        named(self.name)
        finite(self.min_value, self.max_value)
        if self.min_value >= self.max_value:
            raise ValueError("Invalid joint interval")

    @property
    def min_deg(self) -> float:
        return self.min_value

    @property
    def max_deg(self) -> float:
        return self.max_value

    def contains(self, angle_deg: float) -> bool:
        return self.min_deg <= angle_deg <= self.max_deg


@dataclass(frozen=True, slots=True)
class MonitorProfile:
    stale_after_s: float = 0.5
    min_voltage_v: float | None = None
    max_voltage_v: float | None = None
    max_current_a: float | None = None
    max_temperature_c: float | None = None
    max_load_fraction: float | None = None
    # How far past its limit a joint may be measured while it follows a stream of targets.
    # Targets themselves never pass the limit. Ordinary moves allow nothing.
    overtravel_deg: float = 3.0

    def __post_init__(self) -> None:
        positive(self.stale_after_s)
        finite(self.overtravel_deg)
        if self.overtravel_deg < 0:
            raise ValueError("Overtravel cannot be negative")
        for limit in (
            self.min_voltage_v,
            self.max_voltage_v,
            self.max_current_a,
            self.max_temperature_c,
            self.max_load_fraction,
        ):
            if limit is not None:
                positive(limit)
        if (
            self.min_voltage_v is not None
            and self.max_voltage_v is not None
            and self.min_voltage_v >= self.max_voltage_v
        ):
            raise ValueError("Invalid voltage range")
        if self.max_load_fraction is not None and self.max_load_fraction > 1:
            raise ValueError("Load threshold must be a fraction")


@dataclass(frozen=True, slots=True)
class ActuatorControlProfile:
    name: str
    pid_profile: PIDProfile | None
    limit_profile: ActuatorLimitProfile
    tolerance_deg: float = 0.5
    target_timeout_s: float = 2.0

    def __post_init__(self) -> None:
        named(self.name)
        positive(self.tolerance_deg, self.target_timeout_s)
        require_instance(self.limit_profile, ActuatorLimitProfile)
        if self.pid_profile is not None:
            require_instance(self.pid_profile, PIDProfile)


@dataclass(frozen=True, slots=True)
class ActuatorProfile(ActuatorControlProfile):
    monitor: MonitorProfile = MonitorProfile()
    model: MotorSpec | None = None
    calibration: CalibrationProfile | None = None

    def __post_init__(self) -> None:
        ActuatorControlProfile.__post_init__(self)
        require_instance(self.monitor, MonitorProfile)
        if self.model is not None:
            require_instance(self.model, MotorSpec)
        if self.calibration is not None:
            require_instance(self.calibration, CalibrationProfile)


# Simulator exercise thresholds. These are not physical protection settings.
DEMO_MONITOR = MonitorProfile(0.5, 11.4, 12.6, 1.5, 60, 0.8)


def _preset(name: str, lower: float, upper: float) -> ActuatorProfile:
    return ActuatorProfile(
        name, None, ActuatorLimitProfile(name, lower, upper), monitor=DEMO_MONITOR, model=C018
    )


PRACTICE = _preset("practice", -45, 45)
# Signed joint angles from the assembled V1 URDF. No assumed physical horn alignment.
V1_RIGHT_KNEE = _preset("R_J4_Knee_Pitch", 0, degrees(1.34390))
V1_LEFT_ANKLE = _preset("L_J6_Ankle_Roll", -degrees(0.43633), degrees(0.43633))


@dataclass(frozen=True, slots=True)
class EncoderProfile:
    ticks_per_turn: int = 4096
    zero_ticks: int = 2048
    direction: Literal[-1, 1] = 1

    def __post_init__(self) -> None:
        integer(self.ticks_per_turn, 2, 2**32)
        integer(self.zero_ticks, 0, self.ticks_per_turn - 1)
        if type(self.direction) is not int or self.direction not in (-1, 1):
            raise ValueError("Direction must be +1 or -1")

    def angle(self, ticks: int) -> float:
        integer(ticks, 0, self.ticks_per_turn - 1)
        return self.direction * (ticks - self.zero_ticks) * 360 / self.ticks_per_turn

    def ticks(self, angle_deg: float) -> int:
        finite(angle_deg)
        result = round(self.zero_ticks + self.direction * angle_deg * self.ticks_per_turn / 360)
        integer(result, 0, self.ticks_per_turn - 1)
        return result


@dataclass(frozen=True, slots=True)
class IMUProfile:
    frame: str = "body"
    accel_bias_m_s2: Vec3 = (0, 0, 0)
    gyro_bias_rad_s: Vec3 = (0, 0, 0)
    max_accel_m_s2: float = 16 * 9.80665
    max_gyro_rad_s: float = 35.0

    def __post_init__(self) -> None:
        named(self.frame)
        vector(self.accel_bias_m_s2)
        vector(self.gyro_bias_rad_s)
        positive(self.max_accel_m_s2, self.max_gyro_rad_s)
