"""Small, caller-scheduled outer loops. No background control threads."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

from microban_signals import Connection

from .device import EventSource
from .events import Event
from .profiles import ActuatorControlProfile, PIDProfile, finite, positive


class DeviceGroup(EventSource):
    """Mount independent sources by name. The group does not own their lifetime."""

    def __init__(self, name: str, *members: EventSource) -> None:
        super().__init__(name)
        self._members = {m.name: m for m in members}
        if len(self._members) != len(members):
            raise ValueError("Duplicate device name")
        if any(m.events.destroyed for m in members):
            raise ValueError("Cannot mount a closed device")
        self._connections: list[Connection[Event]] = [
            m.events.connect(self.events.fire) for m in members
        ]

    @property
    def members(self) -> tuple[EventSource, ...]:
        return tuple(self._members.values())

    def __getitem__(self, name: str) -> EventSource:
        return self._members[name]

    def check_health(self) -> None:
        for member in self.members:
            member.check_health()

    def close(self) -> None:
        for conn in self._connections:
            conn.disconnect()
        self._connections.clear()
        self.events.destroy()


class ControlLoop(Protocol):
    """Replace this algorithm without touching a bus, driver or listener."""

    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float: ...
    def reset(self) -> None: ...


@dataclass(slots=True)
class PIDLoop:
    """Offline outer loop. Output is a proposed position, never an EEPROM write."""

    gains: PIDProfile
    max_rate_deg_s: float
    _integral: float = field(init=False, default=0.0)
    _last: float | None = field(init=False, default=None)

    @classmethod
    def from_profile(cls, profile: ActuatorControlProfile, max_rate_deg_s: float) -> PIDLoop:
        if profile.pid_profile is None:
            raise ValueError("This profile has no host-side PID gains")
        return cls(profile.pid_profile, max_rate_deg_s)

    def __post_init__(self) -> None:
        positive(self.max_rate_deg_s)

    def reset(self) -> None:
        self._integral = 0
        self._last = None

    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
        finite(goal_deg, measured_deg)
        positive(dt_s)
        error = goal_deg - measured_deg
        derivative = 0 if self._last is None else (self._last - measured_deg) / dt_s
        candidate = self._integral + error * dt_s
        g = self.gains
        raw = g.kp * error + g.ki * candidate + g.kd * derivative
        finite(raw)
        rate = min(self.max_rate_deg_s, max(-self.max_rate_deg_s, raw))
        if raw == rate or (raw - rate) * error < 0:
            self._integral = candidate
        self._last = measured_deg
        return measured_deg + dt_s * rate
