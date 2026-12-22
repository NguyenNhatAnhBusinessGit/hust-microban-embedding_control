"""Common lifecycle for devices. The caller owns polling and scheduling."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from time import monotonic
from typing import Generic, TypeVar

from microban_signals import Signal

from .events import Event, Fault, FaultCode, Kind, Record
from .profiles import MonitorProfile, finite, named

T = TypeVar("T", bound=Record)
Clock = Callable[[], float]


class EventSource(ABC):
    """A composable source, suitable for devices or a future rigid body."""

    def __init__(self, name: str) -> None:
        named(name)
        self._name = name
        self.events: Signal[Event] = Signal()

    @property
    def name(self) -> str:
        return self._name

    @abstractmethod
    def check_health(self) -> None: ...


class Device(EventSource, Generic[T]):
    def __init__(self, name: str, monitor: MonitorProfile, clock: Clock = monotonic) -> None:
        super().__init__(name)
        self._monitor = monitor
        self._clock = clock
        self._started = self._now()
        self._latest: T | None = None
        self._faults: dict[FaultCode, Fault] = {}
        self._closed = False
        self.sampled: Signal[T] = Signal()
        self.faulted: Signal[Fault] = Signal()
        self.recovered: Signal[Fault] = Signal()

    @property
    def monitor(self) -> MonitorProfile:
        return self._monitor

    @property
    def latest(self) -> T | None:
        return self._latest

    @property
    def faults(self) -> tuple[Fault, ...]:
        return tuple(self._faults.values())

    @property
    def closed(self) -> bool:
        return self._closed

    def _now(self) -> float:
        now = self._clock()
        finite(now)
        return now

    def _ensure_open(self) -> None:
        if self.closed:
            raise RuntimeError(f"{self.name} is closed")

    def _event(self, kind: Kind, data: Record) -> None:
        if not self.closed:
            self.events.fire(Event(kind, data))

    def _condition(self, code: FaultCode, active: bool, detail: str) -> None:
        if self.closed or active == (code in self._faults):
            return
        fault = Fault(self.name, self._now(), code, detail)
        if active:
            self._faults[code] = fault
        else:
            del self._faults[code]
        self._event(Kind.FAULT if active else Kind.RECOVERED, fault)
        if not self.closed:
            (self.faulted if active else self.recovered).fire(fault)

    def check_health(self) -> None:
        if self.closed:
            return
        last = self._started if self.latest is None else self.latest.time_s
        age = self._now() - last
        if age < 0:
            raise ValueError("Clock moved backwards")
        self._condition(
            FaultCode.STALE, age > self.monitor.stale_after_s, f"Sample age {age:.6f} s"
        )

    def _publish(self, value: T) -> T:
        self._ensure_open()
        if self.latest is not None and value.time_s < self.latest.time_s:
            raise ValueError("Sample time moved backwards")
        self._latest = value
        self._condition(FaultCode.STALE, False, "Fresh sample")
        self._event(Kind.SAMPLE, value)
        if not self.closed:
            self.sampled.fire(value)
        return value

    def close(self) -> None:
        """Detach observers. Closing does not send a motor command."""
        if not self.closed:
            self._closed = True
            self.events.fire(Event(Kind.CLOSED, Record(self.name, self._now())))
            self.events.destroy()
            self.sampled.destroy()
            self.faulted.destroy()
            self.recovered.destroy()
