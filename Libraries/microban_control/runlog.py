"""Log a short run from the existing event stream, without polling any device."""

from __future__ import annotations

import csv
import json
from collections import Counter, deque
from collections.abc import Generator, Mapping
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field, fields
from datetime import datetime, timezone
from math import sqrt
from pathlib import Path
from statistics import fmean, median
from threading import Lock

from .controller import DeviceGroup
from .dashboard import LiveDashboard, report_html
from .events import ControlCommand, Event, Kind, ServoState, Source, check_source
from .graph import Graphs
from .profiles import positive
from .sensors import IMU, Encoder
from .servo import STS3215
from .telemetry import EventLog, Stopwatch

_Device = STS3215 | Encoder | IMU


@dataclass(frozen=True, slots=True)
class _Sample:
    time_s: float
    device: str
    servo_id: int
    interval_s: float | None
    goal_deg: float | None
    command_deg: float | None
    position_deg: float
    error_deg: float | None
    position_ticks: int
    speed_deg_s: float
    voltage_v: float
    current_a: float
    temperature_c: float
    load_fraction: float
    moving: bool
    status: int
    faults: str
    controller: str | None
    controller_dt_s: float | None


def _sample(motor: STS3215, state: ServoState, previous: float | None) -> _Sample:
    # A control tick reads *before* computing its next command. Pair this
    # observation with the command already in effect, never a future write.
    command = motor.last_command
    loop = command if isinstance(command, ControlCommand) else None
    goal = loop.goal_deg if loop else state.target_deg
    return _Sample(
        time_s=state.time_s,
        device=state.device,
        servo_id=motor.servo_id,
        interval_s=None if previous is None else state.time_s - previous,
        goal_deg=goal,
        command_deg=state.target_deg,
        position_deg=state.position_deg,
        error_deg=None if goal is None else goal - state.position_deg,
        position_ticks=state.position_ticks,
        speed_deg_s=state.speed_deg_s,
        voltage_v=state.voltage_v,
        current_a=state.current_a,
        temperature_c=state.temperature_c,
        load_fraction=state.load_fraction,
        moving=state.moving,
        status=state.status,
        faults="|".join(sorted(f.code.value for f in motor.faults)),
        controller=loop.controller if loop else None,
        controller_dt_s=loop.dt_s if loop else None,
    )


def _statistics(samples: list[_Sample], counts: Counter[Kind]) -> dict[str, object]:
    errors = [r.error_deg for r in samples if r.error_deg is not None]
    return {
        "samples": len(samples),
        "tracked_samples": len(errors),
        "rmse_deg": sqrt(fmean(e * e for e in errors)) if errors else None,
        "median_abs_error_deg": median(map(abs, errors)) if errors else None,
        "peak_abs_error_deg": max(map(abs, errors), default=None),
        "final_error_deg": samples[-1].error_deg if samples else None,
        "peak_speed_deg_s": max((abs(r.speed_deg_s) for r in samples), default=None),
        "peak_current_a": max((abs(r.current_a) for r in samples), default=None),
        "min_voltage_v": min((r.voltage_v for r in samples), default=None),
        "max_temperature_c": max((r.temperature_c for r in samples), default=None),
        "max_interval_s": max(
            (r.interval_s for r in samples if r.interval_s is not None), default=None
        ),
        "faulted_samples": sum(bool(r.faults) for r in samples),
        "events": dict(counts),
    }


def _json(path: Path, value: object) -> None:
    with path.open("x", encoding="utf-8") as out:
        json.dump(value, out, indent=2, allow_nan=False)


_WINDOW = 500
_MARKS = 64  # Remembered viewer positions. A forgotten one gets the whole window again.
_COLUMNS = tuple(f.name for f in fields(_Sample))


def _resolve_source(motors: list[STS3215], source: Source | None) -> Source:
    """Label virtual servos automatically. Never guess about any other connection."""
    simulated = [m.simulated for m in motors]
    if source is None:
        if not all(simulated):
            raise ValueError(
                "Cannot tell whether these servos are real. "
                'Pass source="bench" for hardware or source="simulation"'
            )
        return "simulation"
    if source == "bench" and any(simulated):
        raise ValueError('Simulated servos cannot be logged as source="bench"')
    return check_source(source)


@dataclass(frozen=True, slots=True)
class _Mark:
    """How much of the run one viewer already has."""

    rows: int = 0
    graphs: Mapping[str, Mapping[str, int]] = field(default_factory=dict)


class _Recorder:
    def __init__(self, motors: dict[str, STS3215], graphs: Graphs, source: Source) -> None:
        self.motors = motors
        self.source = source
        self.graphs = graphs
        self._lock = Lock()
        self._recent: dict[str, deque[_Sample]] = {name: deque(maxlen=_WINDOW) for name in motors}
        self.rows: list[_Sample] = []
        self.previous: dict[str, float] = {}
        self.counts: dict[str, Counter[Kind]] = {name: Counter() for name in motors}
        self.incidents: list[Event] = []
        self._marks: dict[str, _Mark] = {}
        self._issued = 0

    def record(self, event: Event) -> None:
        data = event.data
        with self._lock:
            if data.device in self.counts:
                self.counts[data.device][event.kind] += 1
            if isinstance(data, ServoState):
                row = _sample(self.motors[data.device], data, self.previous.get(data.device))
                self.rows.append(row)
                self._recent[data.device].append(row)
                self.previous[data.device] = data.time_s
            if event.kind in (Kind.FAULT, Kind.RECOVERED, Kind.LIMIT, Kind.REJECTED):
                self.incidents.append(event)

    def update(self, folder: Path, label: str, after: str | None) -> dict[str, object]:
        """What a viewer is missing. Without a known mark it gets the recent window.

        The control loop shares this processor, so the browser does the statistics.
        """
        with self._lock:
            mark = self._marks.get(after) if after is not None else None
            total = len(self.rows)
            if mark is not None and total - mark.rows <= _WINDOW * len(self.motors):
                rows = self.rows[mark.rows :]
            else:
                mark = None
                rows = [r for recent in self._recent.values() for r in recent]
            counts = {name: dict(c) for name, c in self.counts.items()}
            incidents = self.incidents[-50:]
        graphs, seen = self.graphs.since(mark.graphs if mark is not None else {}, _WINDOW)
        with self._lock:
            self._issued += 1
            token = f"{folder.name}-{self._issued}"
            self._marks[token] = _Mark(total, seen)
            while len(self._marks) > _MARKS:
                del self._marks[next(iter(self._marks))]
        return {
            "summary": {
                "source": self.source,
                "run": folder.name,
                "label": label,
                "status": "running",
                "exception": None,
                "motors": {name: {"events": events} for name, events in counts.items()},
            },
            "samples": [{key: getattr(row, key) for key in _COLUMNS} for row in rows],
            "incidents": [asdict(event) for event in incidents],
            "graphs": graphs,
            "window": _WINDOW,
            "mark": token,
            "added": mark is not None,
        }

    def snapshot(
        self, folder: Path, label: str, status: str, failure: str | None
    ) -> dict[str, object]:
        """The whole finished run."""
        rows, counts, incidents = self.rows, self.counts, self.incidents
        summary = {
            "source": self.source,
            "run": folder.name,
            "label": label,
            "status": status,
            "exception": failure,
            "motors": {
                name: _statistics([r for r in rows if r.device == name], events)
                for name, events in counts.items()
            },
        }
        return {
            "summary": summary,
            "samples": [{key: getattr(row, key) for key in _COLUMNS} for row in rows],
            "incidents": [asdict(event) for event in incidents],
            "graphs": self.graphs.snapshot(),
            "window": None,
        }

    def finish(self, folder: Path, label: str, failure: str | None) -> dict[str, object]:
        with (folder / "samples.csv").open("x", newline="", encoding="utf-8") as out:
            writer = csv.DictWriter(out, fieldnames=_COLUMNS)
            writer.writeheader()
            for row in self.rows:
                writer.writerow(asdict(row))

        status = "complete" if failure is None else "interrupted"
        data = self.snapshot(folder, label, status, failure)
        _json(folder / "summary.json", data["summary"])
        _json(folder / "graphs.json", data["graphs"])
        with (folder / "report.html").open("x", encoding="utf-8") as out:
            out.write(report_html(data))
        return data


@contextmanager
def record_run(
    *devices: _Device,
    root: Path = Path("runs"),
    label: str = "Servo practice",
    step_s: float | None = None,
    parameters: Mapping[str, str | float | bool] | None = None,
    graphs: Graphs | None = None,
    live: LiveDashboard | None = None,
    source: Source | None = None,
    stopwatch: Stopwatch | None = None,
) -> Generator[Path, None, None]:
    """Capture a finite run. Optionally serve a rolling view on loopback.

    Virtual servos are labelled "simulation". Any other connection needs an explicit
    source. Use distinct device names and one shared clock. Own the scheduling
    and shutdown in your loop. Pass a stopwatch to learn how long recording took. Exiting this context never moves or closes a motor.
    """
    if step_s is not None:
        positive(step_s)
    motors = {d.name: d for d in devices if isinstance(d, STS3215)}
    if not motors:
        raise ValueError("Include at least one STS3215")
    origin = _resolve_source(list(motors.values()), source)
    group = DeviceGroup("recorder", *devices)
    try:
        folder = root / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        folder.mkdir(parents=True, exist_ok=False)
        settings: dict[str, object] = {
            "source": origin,
            "label": label,
            "step_s": step_s,
            "servos": [asdict(m.config) for m in motors.values()],
            "parameters": dict(parameters or {}),
            "sensors": {
                d.name: asdict(d.profile) for d in devices if isinstance(d, (Encoder, IMU))
            },
        }
        # Preserve the original practice export for a single encoder and IMU.
        for key, sensor_type in (("encoder", Encoder), ("imu", IMU)):
            matches = [d for d in devices if isinstance(d, sensor_type)]
            if len(matches) == 1:
                settings[key] = asdict(matches[0].profile)
        _json(folder / "profiles.json", settings)
        recorder = _Recorder(motors, graphs if graphs is not None else Graphs(), origin)
        if live is not None:
            live.watch(lambda after: recorder.update(folder, label, after))
        watch = stopwatch if stopwatch is not None else Stopwatch()

        def record(event: Event) -> None:
            with watch:
                recorder.record(event)

        group.events.connect(record)
        failure = None
        try:
            with EventLog(folder / "events.jsonl", group, stopwatch=watch):
                yield folder
        except BaseException as exc:
            failure = type(exc).__name__
            raise
        finally:
            data = recorder.finish(folder, label, failure)
            if live is not None:
                live.finish(data)
    finally:
        group.close()
