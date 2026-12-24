"""Load a saved run back into the typed records that were logged.

Reads profiles.json and events.jsonl, so a run cut off by a crash still loads.
Nothing here opens a port, moves a servo or changes the run folder.
"""

from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

from .events import (
    ControlCommand,
    EncoderState,
    Event,
    Fault,
    FaultCode,
    IMUState,
    Kind,
    Motion,
    Record,
    Rejection,
    ServoState,
    Source,
    check_source,
)

# Every payload each kind can carry. The logged field names identify which one it is.
_PAYLOADS: dict[Kind, tuple[type[Record], ...]] = {
    Kind.SAMPLE: (ServoState, EncoderState, IMUState),
    Kind.FAULT: (Fault,),
    Kind.RECOVERED: (Fault,),
    Kind.COMMANDED: (Motion, ControlCommand),
    Kind.LIMIT: (Rejection,),
    Kind.REJECTED: (Rejection,),
    Kind.REACHED: (Motion,),
    Kind.STOPPED: (Record,),
    Kind.CLOSED: (Record,),
}
_FIELDS = {cls: {f.name for f in fields(cls)} for group in _PAYLOADS.values() for cls in group}


@dataclass(frozen=True, slots=True)
class RecordedRun:
    """One run. Times are seconds on the device clock and angles are joint degrees.

    status is "complete", "interrupted" by an exception, or "partial" when the
    recorder never finished. The per-device series keep the logged order.
    """

    folder: Path
    source: Source
    label: str
    status: str
    step_s: float | None
    settings: Mapping[str, object]
    events: tuple[Event, ...]
    samples: Mapping[str, tuple[ServoState, ...]]
    commands: Mapping[str, tuple[Motion, ...]]
    encoders: Mapping[str, tuple[EncoderState, ...]]
    imus: Mapping[str, tuple[IMUState, ...]]


def _no_constant(name: str) -> float:
    raise ValueError(f"Non-finite number {name}")


def _parse(text: str, where: str) -> dict[str, object]:
    try:
        value = json.loads(text, parse_constant=_no_constant)
    except ValueError as exc:
        raise ValueError(f"{where}: {exc}") from exc
    if not isinstance(value, dict):
        raise ValueError(f"{where}: expected a JSON object")
    return value


def _event(row: dict[str, object], where: str) -> Event:
    data = row.get("data")
    try:
        kind = Kind(row.get("kind"))
        if isinstance(data, dict):
            for cls in _PAYLOADS[kind]:
                if data.keys() == _FIELDS[cls]:
                    values: dict[str, Any] = {
                        k: tuple(v) if isinstance(v, list) else v for k, v in data.items()
                    }
                    if cls is Fault:
                        values["code"] = FaultCode(values["code"])
                    return Event(kind, cls(**values))
    except ValueError as exc:
        raise ValueError(f"{where}: {exc}") from exc
    raise ValueError(f"{where}: unexpected fields for a {kind.value} event")


def _events(path: Path, *, finished: bool) -> tuple[Event, ...]:
    *lines, tail = path.read_text(encoding="utf-8").split("\n")
    # Each event ends with a newline. A crash can leave one half-written line.
    if tail and finished:
        raise ValueError(f"{path.name}: the last line of a finished run is cut off")
    return tuple(
        _event(_parse(line, where), where)
        for where, line in ((f"{path.name} line {i}", s) for i, s in enumerate(lines, 1))
    )


def _motor_names(settings: Mapping[str, object]) -> list[str]:
    servos = settings.get("servos")
    if not isinstance(servos, list) or not all(isinstance(s, dict) for s in servos):
        raise ValueError("profiles.json: missing the recorded servos")
    return [s.get("name") or f"sts-{s.get('servo_id')}" for s in servos]


def load_run(folder: str | Path) -> RecordedRun:
    """Read one folder written by record_run. Check source before mixing runs."""
    folder = Path(folder)
    settings = _parse((folder / "profiles.json").read_text(encoding="utf-8"), "profiles.json")
    source = check_source(settings.get("source"))
    status = "partial"
    finished = (folder / "summary.json").is_file()
    if finished:
        summary = _parse((folder / "summary.json").read_text(encoding="utf-8"), "summary.json")
        if summary.get("source") != source:
            raise ValueError("profiles.json and summary.json disagree about the source")
        status = str(summary.get("status"))
    step = settings.get("step_s")
    events = _events(folder / "events.jsonl", finished=finished)

    motors = _motor_names(settings)
    samples: dict[str, list[ServoState]] = {name: [] for name in motors}
    commands: dict[str, list[Motion]] = {name: [] for name in motors}
    encoders: dict[str, list[EncoderState]] = {}
    imus: dict[str, list[IMUState]] = {}
    for event in events:
        data = event.data
        if isinstance(data, ServoState):
            samples.setdefault(data.device, []).append(data)
        elif isinstance(data, EncoderState):
            encoders.setdefault(data.device, []).append(data)
        elif isinstance(data, IMUState):
            imus.setdefault(data.device, []).append(data)
        elif isinstance(data, Motion) and event.kind is Kind.COMMANDED:
            commands.setdefault(data.device, []).append(data)
    return RecordedRun(
        folder=folder,
        source=source,
        label=str(settings.get("label")),
        status=status,
        step_s=float(step) if isinstance(step, (int, float)) else None,
        settings=settings,
        events=events,
        samples={k: tuple(v) for k, v in samples.items()},
        commands={k: tuple(v) for k, v in commands.items()},
        encoders={k: tuple(v) for k, v in encoders.items()},
        imus={k: tuple(v) for k, v in imus.items()},
    )
