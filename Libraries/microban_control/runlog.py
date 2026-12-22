"""Log a short simulation from the existing event stream, without polling any device."""

from __future__ import annotations

import csv
import json
from collections import Counter
from collections.abc import Generator, Mapping
from contextlib import contextmanager
from dataclasses import asdict, dataclass, fields
from datetime import datetime, timezone
from importlib.resources import files
from math import sqrt
from pathlib import Path
from statistics import fmean, median

from .controller import DeviceGroup
from .events import ControlCommand, Event, Kind, ServoState
from .profiles import positive
from .sensors import IMU, Encoder
from .servo import STS3215
from .telemetry import EventLog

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


class _Recorder:
    def __init__(self, motors: dict[str, STS3215]) -> None:
        self.motors = motors
        self.rows: list[_Sample] = []
        self.previous: dict[str, float] = {}
        self.counts: dict[str, Counter[Kind]] = {name: Counter() for name in motors}
        self.incidents: list[Event] = []

    def record(self, event: Event) -> None:
        data = event.data
        if data.device in self.counts:
            self.counts[data.device][event.kind] += 1
        if isinstance(data, ServoState):
            self.rows.append(
                _sample(self.motors[data.device], data, self.previous.get(data.device))
            )
            self.previous[data.device] = data.time_s
        if event.kind in (Kind.FAULT, Kind.RECOVERED, Kind.LIMIT, Kind.REJECTED):
            self.incidents.append(event)

    def finish(self, folder: Path, label: str, failure: str | None) -> None:
        with (folder / "samples.csv").open("x", newline="", encoding="utf-8") as out:
            writer = csv.DictWriter(out, fieldnames=[f.name for f in fields(_Sample)])
            writer.writeheader()
            for row in self.rows:
                writer.writerow(asdict(row))

        summary = {
            "source": "simulation",
            "run": folder.name,
            "label": label,
            "status": "complete" if failure is None else "interrupted",
            "exception": failure,
            "motors": {
                name: _statistics([r for r in self.rows if r.device == name], counts)
                for name, counts in self.counts.items()
            },
        }
        _json(folder / "summary.json", summary)
        template = files("microban_control").joinpath("report.html").read_text(encoding="utf-8")
        payload = json.dumps(
            {
                "summary": summary,
                "samples": [asdict(r) for r in self.rows],
                "incidents": [asdict(event) for event in self.incidents],
            },
            allow_nan=False,
        ).replace("<", "\\u003c")
        with (folder / "report.html").open("x", encoding="utf-8") as out:
            out.write(template.replace("__RUN_DATA__", payload))


@contextmanager
def record_run(
    *devices: _Device,
    root: Path = Path("runs"),
    label: str = "Servo practice",
    step_s: float | None = None,
    parameters: Mapping[str, str | float | bool] | None = None,
) -> Generator[Path, None, None]:
    """Capture a finite simulation. Only the event journal is streamed during the run.

    Use distinct device names and one shared simulation clock. Own the scheduling
    and shutdown in your loop. Exiting this context never moves or closes a motor.
    """
    if step_s is not None:
        positive(step_s)
    motors = {d.name: d for d in devices if isinstance(d, STS3215)}
    if not motors:
        raise ValueError("Include at least one STS3215")
    group = DeviceGroup("recorder", *devices)
    try:
        folder = root / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        folder.mkdir(parents=True, exist_ok=False)
        settings: dict[str, object] = {
            "source": "simulation",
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
        recorder = _Recorder(motors)
        group.events.connect(recorder.record)
        failure = None
        try:
            with EventLog(folder / "events.jsonl", group):
                yield folder
        except BaseException as exc:
            failure = type(exc).__name__
            raise
        finally:
            recorder.finish(folder, label, failure)
    finally:
        group.close()
