"""Single-clock scheduling. Rates and tick indices use integer arithmetic."""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum

Step = Callable[[float], None]
_log = logging.getLogger(__name__)


class Phase(Enum):
    SAFETY = "safety"
    CONTROL = "control"
    OBSERVE = "observe"


@dataclass(eq=False, slots=True)
class StepConnection:
    callback: Step
    hz: int
    priority: int
    phase: Phase
    _connected: bool = True
    _last_tick: int | None = None

    @property
    def connected(self) -> bool:
        return self._connected

    def disconnect(self) -> None:
        self._connected = False

    def reconnect(self) -> None:
        if not self._connected:
            self._last_tick = None
            self._connected = True

    def invoke(self, tick: int, base: int) -> None:
        if not self.connected:
            return
        # Cross a frequency boundary. 30 Hz on 100 Hz is due at 0, 4, 7, 10...
        if tick and tick * self.hz // base == (tick - 1) * self.hz // base:
            return
        dt = 1 / self.hz if self._last_tick is None else (tick - self._last_tick) / base
        self._last_tick = tick
        self.callback(dt)


class Scheduler:
    def __init__(self, frequency: int) -> None:
        if type(frequency) is not int or frequency < 1:
            raise ValueError("Use a positive integer master frequency")
        self.frequency = frequency
        self._tasks: list[StepConnection] = []

    def connect(
        self, phase: Phase, callback: Step, hz: int | None, priority: int
    ) -> StepConnection:
        rate = self.frequency if hz is None else hz
        if type(rate) is not int or not 1 <= rate <= self.frequency:
            raise ValueError(f"Use an integer rate from 1 to {self.frequency} Hz")
        if type(priority) is not int or not callable(callback):
            raise TypeError("Expected an integer priority and a callback")
        handle = StepConnection(callback, rate, priority, phase)
        self._tasks.append(handle)
        self._tasks.sort(key=lambda task: task.priority)
        return handle

    def dispatch(self, phase: Phase, tick: int, stopping: Callable[[], bool]) -> None:
        for task in tuple(self._tasks):
            if stopping():
                return
            if task.phase is phase:
                try:
                    task.invoke(tick, self.frequency)
                except Exception:
                    if phase is not Phase.OBSERVE:
                        raise
                    _log.exception("Observer failed at tick %d", tick)

    def describe(self) -> list[dict[str, str | int]]:
        return [
            {
                "phase": task.phase.value,
                "hz": task.hz,
                "priority": task.priority,
                "callback": f"{getattr(task.callback, '__module__', '')}.{getattr(task.callback, '__qualname__', type(task.callback).__name__)}",
            }
            for phase in Phase
            for task in self._tasks
            if task.phase is phase
        ]

    def close(self) -> None:
        for task in self._tasks:
            task.disconnect()
        self._tasks.clear()
