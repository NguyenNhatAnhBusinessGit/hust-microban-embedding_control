"""Run-owned traces. A controller thread appends points or binds timestamped
signals. A viewer can copy recent history. The runtime closes subscriptions.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from threading import Lock
from typing import Protocol, TypeVar

from microban_signals import Connection, Signal

from .profiles import finite, named


class Timestamped(Protocol):
    """Device records and user-defined signals can share a time axis."""

    @property
    def time_s(self) -> float: ...


T = TypeVar("T", bound=Timestamped)
Point = tuple[float, float]


class Graph:
    """One Y unit, one or more named series, time in simulation seconds."""

    def __init__(self, name: str, unit: str = "") -> None:
        named(name)
        if not isinstance(unit, str):
            raise TypeError("Unit must be a string")
        self._name = name
        self._unit = unit
        self._series: dict[str, list[Point]] = {}
        self._disconnect: list[Callable[[], None]] = []
        self._closed = False
        self._lock = Lock()

    @property
    def name(self) -> str:
        return self._name

    @property
    def unit(self) -> str:
        return self._unit

    def add_value(self, time_s: float, value: float, *, series: str = "Value") -> None:
        """Append at the source timestamp. Equal times retain insertion order."""
        finite(time_s, value)
        named(series)
        with self._lock:
            if self._closed:
                raise RuntimeError("Graph is closed")
            points = self._series.setdefault(series, [])
            if points and time_s < points[-1][0]:
                raise ValueError(f"Time moved backwards in {self.name} / {series}")
            points.append((time_s, value))

    def plot(
        self, signal: Signal[T], select: Callable[[T], float], *, series: str = "Value"
    ) -> Connection[T]:
        """Subscribe once during setup. The source supplies time_s for every point."""
        if self._closed:
            raise RuntimeError("Graph is closed")
        named(series)

        def append(sample: T) -> None:
            self.add_value(sample.time_s, select(sample), series=series)

        connection = signal.connect(append)
        self._disconnect.append(connection.disconnect)
        return connection

    def since(self, seen: Mapping[str, int], tail: int) -> tuple[dict[str, object], dict[str, int]]:
        """Points after the counts in seen, at most tail per series, and the new counts."""
        with self._lock:
            counts = {name: len(points) for name, points in self._series.items()}
            series = {
                name: points[max(seen.get(name, 0), counts[name] - tail) :]
                for name, points in self._series.items()
            }
        return {"name": self.name, "unit": self.unit, "series": series}, counts

    def snapshot(self, tail: int | None = None) -> dict[str, object]:
        if tail is not None and (type(tail) is not int or tail <= 0):
            raise ValueError("Choose a positive history length")
        with self._lock:
            series = {k: v[-tail:] if tail else v.copy() for k, v in self._series.items()}
        return {"name": self.name, "unit": self.unit, "series": series}

    def close(self) -> None:
        self._closed = True
        for disconnect in self._disconnect:
            disconnect()
        self._disconnect.clear()


class Graphs:
    """Registry scoped to one run. Graph names are unique within this registry."""

    def __init__(self) -> None:
        self._graphs: dict[str, Graph] = {}
        self._lock = Lock()
        self._closed = False

    def create_graph(self, name: str, *, unit: str = "") -> Graph:
        graph = Graph(name, unit)
        with self._lock:
            if self._closed:
                raise RuntimeError("Graph registry is closed")
            if name in self._graphs:
                raise ValueError(f"Duplicate graph name: {name}")
            self._graphs[name] = graph
        return graph

    def since(
        self, seen: Mapping[str, Mapping[str, int]], tail: int
    ) -> tuple[list[dict[str, object]], dict[str, dict[str, int]]]:
        with self._lock:
            graphs = list(self._graphs.values())
        found = {g.name: g.since(seen.get(g.name, {}), tail) for g in graphs}
        return [data for data, _ in found.values()], {k: n for k, (_, n) in found.items()}

    def snapshot(self, tail: int | None = None) -> list[dict[str, object]]:
        with self._lock:
            graphs = list(self._graphs.values())
        return [graph.snapshot(tail) for graph in graphs]

    def close(self) -> None:
        with self._lock:
            self._closed = True
            for graph in self._graphs.values():
                graph.close()
