"""Structured offline logs with explicit subscriptions and a joint trial exporter."""

from __future__ import annotations

import json
import logging
from collections.abc import Callable
from dataclasses import asdict
from pathlib import Path
from queue import SimpleQueue
from threading import Thread
from time import perf_counter
from types import TracebackType
from typing import TextIO

from microban_signals import Connection

from .device import EventSource
from .events import Event, Fault, Kind, ServoState, Source, check_source

_log = logging.getLogger(__name__)


class Stopwatch:
    """Total real time spent inside measured blocks. One thread only."""

    def __init__(self, clock: Callable[[], float] = perf_counter) -> None:
        self.spent_s = 0.0
        self._clock = clock
        self._start = 0.0

    def __enter__(self) -> None:
        self._start = self._clock()

    def __exit__(self, *error: object) -> None:
        self.spent_s += self._clock() - self._start


class EventLog:
    """Write each event once. Use a new path for every run.

    A thread does the writing, because an SD card can block for tens of milliseconds.
    close() waits until every event is saved and raises the first write error. If the
    whole process is killed, events still in the queue are lost.
    """

    def __init__(
        self, path: Path, source: EventSource, *, stopwatch: Stopwatch | None = None
    ) -> None:
        if source.events.destroyed:
            raise ValueError("Cannot log a closed event source")
        self.path = path
        self.error: OSError | None = None
        self._watch = stopwatch if stopwatch is not None else Stopwatch()
        self._file: TextIO = path.open("x", encoding="utf-8")
        self._queue: SimpleQueue[Event | None] = SimpleQueue()
        self._thread = Thread(target=self._save, name="event-log", daemon=True)
        self._thread.start()
        self._conn: Connection[Event] = source.events.connect(self._add)

    def _add(self, event: Event) -> None:
        if self.error is not None:
            self._conn.disconnect()
            return
        with self._watch:
            self._queue.put(event)

    def _save(self) -> None:
        while (event := self._queue.get()) is not None:
            if self.error is not None:
                continue  # Keep emptying the queue so close() can finish.
            try:
                self._file.write(json.dumps(asdict(event), allow_nan=False) + "\n")
                self._file.flush()
            except OSError as exc:
                _log.exception("Event log stopped")
                self.error = exc
            except Exception:
                _log.exception("Event could not be saved")  # Only this one is lost.

    def close(self) -> None:
        self._conn.disconnect()
        if self._thread.is_alive():
            self._queue.put(None)
            self._thread.join()
        self._file.close()
        if self.error is not None:
            raise self.error

    def __enter__(self) -> EventLog:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()


class JointTrace:
    """Collect one uninterrupted trial. Raw dropouts stay in EventLog."""

    def __init__(self, device: str, *, source: Source) -> None:
        self.device = device
        self.source = check_source(source)
        self._active: set[str] = set()
        self._rows: list[tuple[ServoState, str]] = []

    def record(self, event: Event) -> None:
        value = event.data
        if value.device != self.device:
            return
        if isinstance(value, Fault):
            if event.kind == Kind.FAULT:
                self._active.add(value.code.value)
            elif event.kind == Kind.RECOVERED:
                self._active.discard(value.code.value)
        if isinstance(value, ServoState) and value.target_deg is not None:
            self._rows.append((value, ",".join(sorted(self._active))))

    def _samples(self) -> list[dict[str, float | str | None]]:
        if len(self._rows) < 2:
            raise ValueError("Need two commanded samples")
        result: list[dict[str, float | str | None]] = []
        first = self._rows[0][0].time_s
        prev = float("-inf")
        for state, faults in self._rows:
            if state.time_s <= prev:
                raise ValueError("Trial times must increase strictly")
            prev = state.time_s
            result.append(
                dict(
                    time_s=state.time_s - first,
                    command_deg=state.target_deg,
                    angle_deg=state.position_deg,
                    rail_V=state.voltage_v,
                    current_A=state.current_a,
                    temperature_C=state.temperature_c,
                    applied_Nm=None,
                    fault=faults,
                )
            )
        return result

    def export(self, path: Path, *, joint: str, suggested_id: int, run: str) -> None:
        """Use the team's trial log contract. No hardware ID is inferred."""
        obj = dict(
            source=self.source,
            joint=joint,
            suggested_id=suggested_id,
            run=run,
            samples=self._samples(),
        )
        with path.open("x", encoding="utf-8") as out:
            json.dump(obj, out, allow_nan=False, indent=2)

    def plot(self, path: Path) -> None:
        """Render the command and encoder curves against elapsed seconds."""
        from html import escape

        self._samples()
        t0 = self._rows[0][0].time_s
        duration = self._rows[-1][0].time_s - t0
        observed = [(s.time_s - t0, s.position_deg) for s, _ in self._rows]
        goals = [(s.time_s - t0, s.target_deg) for s, _ in self._rows if s.target_deg is not None]
        values = [y for _, y in observed + goals]
        lo, hi = min(values) - 1, max(values) + 1

        def x(t: float) -> float:
            return 70 + t / duration * 680

        def y(v: float) -> float:
            return 306 - (v - lo) / (hi - lo) * 220

        def line(points: list[tuple[float, float]], color: str) -> str:
            coords = " ".join(f"{x(t):.2f},{y(v):.2f}" for t, v in points)
            return f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="3"/>'

        steps = [goals[0]]
        for t, value in goals[1:]:
            steps.extend(((t, steps[-1][1]), (t, value)))
        with path.open("x", encoding="utf-8") as out:
            out.write(
                '<svg xmlns="http://www.w3.org/2000/svg" width="800" height="375" viewBox="0 0 800 375">'
                '<rect width="800" height="375" fill="#101d2d"/><g font-family="Segoe UI,sans-serif" fill="#e5edf7">'
                f'<text x="32" y="34" font-size="21">{escape(self.device)} · {self.source} position (deg)</text>'
                '<text x="70" y="64" fill="#ffba69">Command</text><text x="176" y="64" fill="#48ddcd">Encoder</text>'
            )
            for i in range(5):
                v = lo + i * (hi - lo) / 4
                t = i * duration / 4
                out.write(
                    f'<path d="M70 {y(v)} H750" stroke="#314158"/><text x="58" y="{y(v) + 4}" text-anchor="end">{v:.1f}</text>'
                    f'<text x="{x(t)}" y="329" text-anchor="middle">{t:.2f}</text>'
                )
            out.write(line(steps, "#ffba69") + line(observed, "#48ddcd"))
            out.write(
                '<text x="410" y="360" text-anchor="middle">Elapsed time (s)</text></g></svg>'
            )
