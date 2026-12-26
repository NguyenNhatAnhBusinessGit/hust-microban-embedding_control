"""Device-independent joint motion and lifecycle. Angles are in degrees."""

from __future__ import annotations

from abc import abstractmethod
from collections.abc import Callable, Generator
from contextlib import contextmanager
from dataclasses import replace
from time import monotonic
from typing import Generic, TypeVar

from equations import CalibrationProfile
from microban_signals import Signal

from .controller import ControlLoop
from .device import Clock, Device
from .events import (
    ActuatorState,
    ControlCommand,
    FaultCode,
    Kind,
    Motion,
    Record,
    Rejection,
    Setpoint,
)
from .profiles import ActuatorLimitProfile, ActuatorProfile, finite, positive
from .protocol import BusError

S = TypeVar("S", bound=ActuatorState)
R = TypeVar("R")
_LINK_ERRORS = (
    FaultCode.TIMEOUT,
    FaultCode.DISCONNECTED,
    FaultCode.CHECKSUM,
    FaultCode.BAD_FRAME,
    FaultCode.WRONG_ID,
)


class CommandRejected(ValueError):
    """The requested motion did not pass local policy."""


class Actuator(Device[S], Generic[S]):
    """Provide three I/O hooks. The base handles faults, limits and lifecycle."""

    def __init__(self, name: str, profile: ActuatorProfile, *, clock: Clock = monotonic) -> None:
        super().__init__(name, profile.monitor, clock)
        self._profile = profile
        self._target: Motion | None = None
        self._pending_since: float | None = None
        self._stage: Callable[[Motion], None] | None = None
        self.commanded: Signal[Motion] = Signal()
        self.target_reached: Signal[Motion] = Signal()
        self.limit_hit: Signal[Rejection] = Signal()
        self.rejected: Signal[Rejection] = Signal()
        self.stopped: Signal[Record] = Signal()

    @property
    def profile(self) -> ActuatorProfile:
        return self._profile

    @property
    def actuator_profile(self) -> ActuatorProfile:
        return self.profile

    @property
    def limits(self) -> ActuatorLimitProfile:
        return self.profile.limit_profile

    @property
    def calibration(self) -> CalibrationProfile | None:
        """Explicit simulation profile, or None to inherit the scene defaults."""
        return self.profile.calibration

    @property
    def last_command(self) -> Motion | None:
        """Latest acknowledged target, including controller inputs where available."""
        return self._target

    @property
    def target_deg(self) -> float | None:
        return None if self._target is None else self._target.target_deg

    @abstractmethod
    def _read(self) -> S: ...

    @abstractmethod
    def _move(self, angle_deg: float) -> None: ...

    @abstractmethod
    def _stop(self) -> None: ...

    def _io(self, action: Callable[[], R]) -> R:
        self._ensure_open()
        try:
            return action()
        except BusError as exc:
            self._condition(exc.code, True, str(exc))
            self.check_health()
            raise

    def _inspect(self, state: S) -> None:
        """Subclasses can add conditions from a sample."""
        # A joint held at its limit swings slightly past it. Stopping would drop the robot.
        slack = self.monitor.overtravel_deg if isinstance(self._target, Setpoint) else 0.0
        inside = self.limits.min_deg - slack <= state.position_deg <= self.limits.max_deg + slack
        self._condition(
            FaultCode.OUT_OF_RANGE,
            not inside,
            f"Observed position {state.position_deg:g} deg",
        )

    def _expiry(self, now: float) -> None:
        if (
            self._pending_since is not None
            and now - self._pending_since > self.profile.target_timeout_s
        ):
            self._condition(FaultCode.TARGET_TIMEOUT, True, f"Target {self.target_deg} deg overdue")

    def check_health(self) -> None:
        super().check_health()
        if not self.closed:
            self._expiry(self._now())

    def poll(self) -> S:
        state = self._io(self._read)
        self._inspect(state)
        for code in _LINK_ERRORS:
            self._condition(code, False, "Valid telemetry frame")
        target = self._target
        reached = (
            self._pending_since is not None
            and target is not None
            and abs(state.position_deg - target.target_deg) <= self.profile.tolerance_deg
        )
        if reached:
            self._condition(FaultCode.TARGET_TIMEOUT, False, "Within position tolerance")
        else:
            self._expiry(state.time_s)
        self._publish(state)
        if (
            reached
            and target is not None
            and self._target is target
            and self._pending_since is not None
            and not self.faults
            and not self.closed
        ):
            self._pending_since = None
            event = Motion(self.name, state.time_s, target.target_deg)
            self._event(Kind.REACHED, event)
            if not self.closed:
                self.target_reached.fire(event)
        return state

    def get_current_position(self) -> float:
        """Read a fresh observation. Use latest for the cached sample."""
        return self.poll().position_deg

    def _reject(self, target: float | None, reason: str, *, limit: bool = False) -> None:
        event = Rejection(self.name, self._now(), target, reason)
        self._event(Kind.LIMIT if limit else Kind.REJECTED, event)
        if limit and not self.closed:
            self.limit_hit.fire(event)
        if not self.closed:
            self.rejected.fire(event)
        raise CommandRejected(reason)

    def validate_target(self, position: float) -> None:
        """Check a joint-space command without issuing it. Preserve rejection events."""
        self._ensure_open()
        try:
            finite(position)
        except ValueError:
            self._reject(None, "Position must be finite")
        if not self.limits.contains(position):
            self._reject(
                position,
                f"Outside [{self.limits.min_deg:g}, {self.limits.max_deg:g}] deg",
                limit=True,
            )

    def step_control(self, loop: ControlLoop, goal_deg: float, dt_s: float) -> float:
        """One feedback step using a caller-owned loop. Validate both input and output."""
        self.validate_target(goal_deg)
        positive(dt_s)
        observed = self.poll() if self._stage is None else self.latest
        if observed is None:
            raise RuntimeError("Scheduled control requires a sample first")
        if self.faults:
            self._reject(goal_deg, "A healthy sample is required for feedback")
        proposed = loop.step(goal_deg, observed.position_deg, dt_s)
        self._submit(
            ControlCommand(
                self.name,
                self._now(),
                proposed,
                goal_deg,
                observed.position_deg,
                observed.time_s,
                dt_s,
                type(loop).__qualname__,
            )
        )
        return proposed

    def move_to_position(self, position: float) -> None:
        self._submit(Motion(self.name, self._now(), position))

    def track_position(self, position: float) -> None:
        """Follow a stream of targets, such as a policy. Limits still apply.

        A policy uses the target like the end of a spring and may hold it out of reach on
        purpose. Unlike move_to_position, not arriving is no fault and arriving is no event.
        The joint may also swing past its limit by the monitor's overtravel_deg.
        """
        self._submit(Setpoint(self.name, self._now(), position))

    @contextmanager
    def scheduled(
        self, stage: Callable[[Motion], None]
    ) -> Generator[Callable[[Motion], None], None, None]:
        """A runtime stages writes during control and receives a commit function."""
        self._ensure_open()
        if self._stage is not None:
            raise RuntimeError("Actuator is already scheduled")
        self._stage = stage
        try:
            yield self._commit
        finally:
            self._stage = None

    def _submit(self, command: Motion) -> None:
        if self._stage is None:
            self._commit(command)
        else:
            self.validate_target(command.target_deg)
            self._stage(command)

    def _commit(self, command: Motion) -> None:
        position = command.target_deg
        self.validate_target(position)
        if self.latest is None:
            self.poll()
        self.check_health()
        if self.faults:
            self._reject(position, "Active faults: " + ", ".join(f.code.value for f in self.faults))
        self._io(lambda: self._move(position))
        self._acknowledge(replace(command, time_s=self._now()))

    def _acknowledge(self, command: Motion) -> None:
        # Keep the latest goal, even if the controller repeats its output.
        # Only a new setpoint restarts a pending command's watchdog.
        if isinstance(command, Setpoint):
            self._pending_since = None
            self._condition(FaultCode.TARGET_TIMEOUT, False, "Following a stream of targets")
        elif self._pending_since is None or command.target_deg != self.target_deg:
            self._pending_since = command.time_s
        self._target = command
        self._event(Kind.COMMANDED, command)
        if not self.closed:
            self.commanded.fire(command)

    def stop(self) -> None:
        """Request a stop even during a fault. Only signal success after acknowledgment."""
        self._io(self._stop)
        self._target = None
        self._pending_since = None
        self._condition(FaultCode.TARGET_TIMEOUT, False, "Target cancelled")
        event = Record(self.name, self._now())
        self._event(Kind.STOPPED, event)
        if not self.closed:
            self.stopped.fire(event)

    def close(self) -> None:
        super().close()
        self.commanded.destroy()
        self.target_reached.destroy()
        self.rejected.destroy()
        self.limit_hit.destroy()
        self.stopped.destroy()
