"""Validated V1 topology and immutable parameter vectors. No simulator imports."""

from __future__ import annotations

import json
import math
from collections.abc import Iterable
from dataclasses import dataclass, fields, replace
from pathlib import Path
from typing import Literal

from equations import CalibrationProfile
from microban_control import C018, ActuatorLimitProfile, ActuatorProfile, ServoConfig
from microban_control.profiles import DEMO_MONITOR, finite

AXES = (
    "J1_Hip_Yaw",
    "J2_Hip_Roll",
    "J3_Hip_Pitch",
    "J4_Knee_Pitch",
    "J5_Ankle_Pitch",
    "J6_Ankle_Roll",
)
JOINT_NAMES = tuple(f"{side}_{axis}" for side in ("R", "L") for axis in AXES)
Mode = Literal["pilot", "expanded"]
SHARED = ("kp_nm_rad", "damping_nm_s_rad", "friction_nm")
PER_JOINT = (*SHARED, "backlash_deg")


def _unique(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("Duplicate JSON key in biped configuration")
    return result


def _object(
    value: object, allowed: set[str], required: set[str] | None = None
) -> dict[str, object]:
    if not isinstance(value, dict):
        raise ValueError("Expected a JSON object")
    missing = (allowed if required is None else required) - value.keys()
    extra = value.keys() - allowed
    if missing or extra:
        raise ValueError(f"Invalid keys, missing {sorted(missing)}, unknown {sorted(extra)}")
    return value


def _profile(base: CalibrationProfile, values: object) -> CalibrationProfile:
    updates = _object(values, {f.name for f in fields(base)}, set())
    finite(*updates.values())
    return replace(
        base, **{name: float(v) for name, v in updates.items() if isinstance(v, (float, int))}
    )


def _servo(name: str, value: object, default: CalibrationProfile) -> ServoConfig:
    row = _object(
        value,
        {"id", "zero_ticks", "direction", "limits_rad", "calibration", "tolerance_deg"},
        {"id", "limits_rad"},
    )
    limits = row["limits_rad"]
    if not isinstance(limits, list) or len(limits) != 2:
        raise ValueError(f"Expected two limits for {name}")
    finite(*limits)
    lower, upper = map(math.degrees, limits)
    if not lower <= 0 <= upper:
        raise ValueError(f"Neutral pose outside limits for {name}")
    sid, zero, direction = row["id"], row.get("zero_ticks", 2048), row.get("direction", 1)
    if (
        type(sid) is not int
        or type(zero) is not int
        or type(direction) is not int
        or direction not in (-1, 1)
    ):
        raise ValueError(f"Invalid id, zero or direction for {name}")
    tol = row.get("tolerance_deg", 1.0)
    if not isinstance(tol, (int, float)):
        raise ValueError(f"Invalid tolerance for {name}")
    profile = ActuatorProfile(
        name,
        None,
        ActuatorLimitProfile(name, lower, upper),
        tolerance_deg=tol,
        monitor=DEMO_MONITOR,
        model=C018,
        calibration=_profile(default, row.get("calibration", {})),
    )
    return ServoConfig(sid, zero, 1 if direction == 1 else -1, name, profile)


@dataclass(frozen=True, slots=True)
class BipedConfig:
    """Canonical right J1..J6, then left J1..J6, independent of JSON order."""

    servos: tuple[ServoConfig, ...]

    def __post_init__(self) -> None:
        if type(self.servos) is not tuple or tuple(c.name for c in self.servos) != JOINT_NAMES:
            raise ValueError("Expected the 12 V1 joints in canonical order")
        if len({c.servo_id for c in self.servos}) != len(JOINT_NAMES):
            raise ValueError("Duplicate biped servo ID")
        for c in self.servos:
            if c.profile.name != c.name or c.profile.calibration is None or c.profile.model != C018:
                raise ValueError(f"Missing C018 profile or mismatched joint for {c.name}")
            if not c.profile.limit_profile.contains(0.0):
                raise ValueError(f"Cannot initialize {c.name} at zero")

    @classmethod
    def load(cls, path: str | Path) -> BipedConfig:
        data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique)
        root = _object(data, {"version", "calibration", "joints"})
        if type(root["version"]) is not int or root["version"] != 1:
            raise ValueError("Unknown biped configuration version")
        defaults = _profile(CalibrationProfile(), root["calibration"])
        rows = _object(root["joints"], set(JOINT_NAMES))
        return cls(tuple(_servo(name, rows[name], defaults) for name in JOINT_NAMES))

    @property
    def calibrations(self) -> dict[str, CalibrationProfile]:
        return {
            c.profile.name: c.profile.calibration
            for c in self.servos
            if c.profile.calibration is not None
        }

    def with_calibration(self, joint: str, profile: CalibrationProfile) -> BipedConfig:
        if joint not in JOINT_NAMES:
            raise KeyError(joint)
        return BipedConfig(
            tuple(
                replace(c, profile=replace(c.profile, calibration=profile))
                if c.name == joint
                else c
                for c in self.servos
            )
        )

    def with_overrides(
        self, *, delay_ms: float | None = None, backlash_deg: float | None = None
    ) -> BipedConfig:
        """Explicit experiment-wide overrides win over per-joint settings."""
        result = self
        for name, p in self.calibrations.items():
            result = result.with_calibration(
                name,
                replace(
                    p,
                    delay_ms=p.delay_ms if delay_ms is None else delay_ms,
                    backlash_deg=p.backlash_deg if backlash_deg is None else backlash_deg,
                ),
            )
        return result

    @staticmethod
    def parameter_names(mode: Mode = "pilot") -> tuple[str, ...]:
        if mode == "pilot":
            return ("delay_ms", *SHARED)
        if mode == "expanded":
            return ("delay_ms", *(f"{key}.{field}" for key in JOINT_NAMES for field in PER_JOINT))
        raise ValueError("Expected pilot or expanded")

    def vector(self, mode: Mode = "pilot") -> tuple[float, ...]:
        """Return physical values. Reject mismatched shared fields instead of averaging."""
        names = self.parameter_names(mode)
        profiles = self.calibrations
        values: list[float] = []
        for name in names:
            if "." in name:
                joint, key = name.split(".")
                values.append(getattr(profiles[joint], key))
            else:
                unique = {getattr(p, name) for p in profiles.values()}
                if len(unique) != 1:
                    raise ValueError(f"{name} is not shared across all joints")
                values.append(unique.pop())
        return tuple(values)

    def with_vector(self, values: Iterable[float], mode: Mode = "pilot") -> BipedConfig:
        """Decode a candidate without mutating the base or carrying episode state."""
        names = self.parameter_names(mode)
        raw = tuple(values)
        if len(raw) != len(names):
            raise ValueError(f"{mode} needs {len(names)} parameters")
        if any(isinstance(v, (str, bytes, bool)) for v in raw):
            raise ValueError("Expected numbers")
        params = dict(zip(names, map(float, raw), strict=True))
        profiles = self.calibrations

        def update(c: ServoConfig) -> ServoConfig:
            joint = c.profile.name
            fields = {
                name.split(".")[-1]: v
                for name, v in params.items()
                if "." not in name or name.startswith(joint + ".")
            }
            profile = replace(profiles[joint], **fields)
            return replace(c, profile=replace(c.profile, calibration=profile))

        return BipedConfig(tuple(update(c) for c in self.servos))
