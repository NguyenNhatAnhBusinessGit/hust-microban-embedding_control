"""Real time spent in each tick, and what a run of them says about the control rate.

Simulation time says when a tick should happen. Everything here is wall-clock time.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

PARTS = ("read", "control", "write", "observe", "log", "simulate")


@dataclass(frozen=True, slots=True)
class TickTiming:
    """One finished tick. time_s is simulation time and the rest is real milliseconds.

    log is the time spent recording events. It is already taken out of the other parts.
    simulate is the stand-in for the robot and disappears on real servos.
    late_ms is how long after its scheduled moment the tick began.
    """

    time_s: float
    began_s: float  # On the runtime's own real clock.
    read_ms: float
    control_ms: float
    write_ms: float
    observe_ms: float
    log_ms: float
    simulate_ms: float
    late_ms: float
    missed: bool  # The work ended after the next tick was due.

    @property
    def work_ms(self) -> float:
        return sum(getattr(self, f"{part}_ms") for part in PARTS)


def percentile(values: Sequence[float], percent: float) -> float:
    """Smallest value that covers the given share. Always one that really occurred."""
    if not values or not 0 < percent <= 100:
        raise ValueError("Give at least one value and a share up to 100")
    ordered = sorted(values)
    return ordered[max(0, -int(-len(ordered) * percent // 100) - 1)]


@dataclass(frozen=True, slots=True)
class Spread:
    typical: float  # Median
    p99: float
    worst: float

    @classmethod
    def of(cls, values: Sequence[float]) -> Spread:
        return cls(percentile(values, 50), percentile(values, 99), max(values))


@dataclass(frozen=True, slots=True)
class BenchmarkResult:
    ticks: int
    wanted_hz: int
    actual_hz: float
    budget_ms: float
    missed: int
    longest_gap_ms: float  # Between the starts of two ticks in a row.
    late_ms: Spread
    work_ms: Spread
    parts_ms: dict[str, Spread]

    @property
    def kept_up(self) -> bool:
        return self.missed == 0


class Benchmark:
    """Collect the ticks of one paced run. Connect add to runtime.timed before start()."""

    def __init__(self, frequency: int) -> None:
        self.frequency = frequency
        self.ticks: list[TickTiming] = []

    def add(self, tick: TickTiming) -> None:
        self.ticks.append(tick)

    def result(self) -> BenchmarkResult:
        if len(self.ticks) < 2:
            raise RuntimeError("Run at least two ticks first")
        starts = [t.began_s for t in self.ticks]
        return BenchmarkResult(
            ticks=len(self.ticks),
            wanted_hz=self.frequency,
            actual_hz=(len(starts) - 1) / (starts[-1] - starts[0]),
            budget_ms=1000 / self.frequency,
            missed=sum(t.missed for t in self.ticks),
            longest_gap_ms=1000 * max(b - a for a, b in zip(starts, starts[1:], strict=False)),
            late_ms=Spread.of([t.late_ms for t in self.ticks]),
            work_ms=Spread.of([t.work_ms for t in self.ticks]),
            parts_ms={
                part: Spread.of([getattr(t, f"{part}_ms") for t in self.ticks]) for part in PARTS
            },
        )
