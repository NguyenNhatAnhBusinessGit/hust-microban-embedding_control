"""Per-joint parameters and the simulated position servo, independent of I/O.

One drive owns its delay line and play operator for one physics session. Its
caller supplies a held command, pre-step state and torque limits. MuJoCo owns
passive damping and Coulomb friction, including stiction. See CALIBRATION.md.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import astuple, dataclass


@dataclass(frozen=True, slots=True)
class CalibrationProfile:
    """V1 assumptions in joint coordinates. Backlash is the full reversal width."""

    delay_ms: float = 0.0
    kp_nm_rad: float = 16.75821560988684
    kd_nm_s_rad: float = 0.131330825597514
    damping_nm_s_rad: float = 0.06
    friction_nm: float = 0.02
    backlash_deg: float = 0.0

    def __post_init__(self) -> None:
        for value in astuple(self):
            if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                raise ValueError("Calibration values must be finite nonnegative numbers")
        if self.delay_ms > 1000 or self.backlash_deg > 360:
            raise ValueError("Expected at most 1000 ms delay and 360 degrees of backlash")

    def delay_steps(self, dt_s: float) -> int:
        """A command first becomes eligible at a substep on or after its deadline."""
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("Invalid physics timestep")
        steps = self.delay_ms / (1000 * dt_s)
        # Rounding error in a whole number of steps must not cost an extra step.
        whole = round(steps)
        return whole if math.isclose(steps, whole, rel_tol=1e-9) else math.ceil(steps)


@dataclass(frozen=True, slots=True)
class DriveOutput:
    delayed_deg: float
    effective_deg: float
    requested_nm: float
    applied_nm: float
    limit_nm: float


class DriveDynamics:
    """Advance exactly once per native step. Reset on torque-off or a new episode."""

    def __init__(self, profile: CalibrationProfile, dt_s: float) -> None:
        self.profile = profile
        self.delay_steps = profile.delay_steps(dt_s)
        self._history: deque[float] = deque()
        self._effective: float | None = None

    def reset(self) -> None:
        self._history.clear()
        self._effective = None

    def prime(self, target_deg: float, position_rad: float) -> None:
        """Start with a command sent long ago, so nothing is still in the delay line."""
        self.reset()
        self._effective = math.degrees(position_rad)
        self._history.extend([target_deg] * self.delay_steps)

    def step(
        self,
        target_deg: float,
        position_rad: float,
        velocity_rad_s: float,
        *,
        rated_nm: float,
        stall_nm: float,
        no_load_rad_s: float,
    ) -> DriveOutput:
        """Delay -> backlash -> PD request -> directional torque-speed envelope."""
        if not all(
            map(
                math.isfinite,
                (target_deg, position_rad, velocity_rad_s, rated_nm, stall_nm, no_load_rad_s),
            )
        ):
            raise ValueError("Non-finite drive input")
        if min(rated_nm, stall_nm, no_load_rad_s) <= 0:
            raise ValueError("Drive limits must be positive")
        if self._effective is None:
            self._effective = math.degrees(position_rad)
            self._history.extend([self._effective] * self.delay_steps)
        self._history.append(target_deg)
        delayed = self._history.popleft()
        p = self.profile
        half = p.backlash_deg / 2
        # The effective command stays put until the opposite flank takes up the slack.
        self._effective = min(delayed + half, max(delayed - half, self._effective))
        error = math.radians(self._effective) - position_rad
        request = p.kp_nm_rad * error - p.kd_nm_s_rad * velocity_rad_s
        if not math.isfinite(request):
            raise ValueError("Non-finite torque request")
        sign = (request > 0) - (request < 0)
        factor = max(0.0, 1 - sign * velocity_rad_s / no_load_rad_s)
        cap = min(rated_nm, stall_nm * factor)
        return DriveOutput(delayed, self._effective, request, max(-cap, min(cap, request)), cap)
