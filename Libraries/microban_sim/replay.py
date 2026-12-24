"""Replay a saved run's commands in MuJoCo and compare the motion with the log.

The log is read only. Commands and stops take effect at their recorded times. Each
simulated reading is taken at the time of the measurement it is compared with. The
measurements never steer the replay, so a wrong model drifts away from the log.
"""

from __future__ import annotations

import csv
import json
import math
from collections import defaultdict
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from statistics import fmean
from typing import Any, Literal, get_args

from assemblies import JOINT_NAMES
from equations import CalibrationProfile
from microban_control import (
    ActuatorLimitProfile,
    ActuatorProfile,
    IMUState,
    Kind,
    Motion,
    RecordedRun,
    ServoConfig,
    ServoState,
)
from microban_control.dashboard import report_html

from .mujoco import setup_mujoco

# How the robot was mounted. "free" stands on the floor, "supported" hangs from a fixed
# pelvis and "bench" is the two separate joints of bench.xml.
Rig = Literal["free", "supported", "bench"]

# The log has no body orientation or velocity. A free replay can only start at rest.
STILL_DEG_S = 10.0
STILL_RAD_S = 0.2
# Clock rounding. A reading at 0.5000000000000003 s belongs to a window that ends at 0.5 s.
SLACK_S = 1e-6


@dataclass(frozen=True, slots=True)
class Comparison:
    """One channel. The columns have equal length and use the log's clock."""

    time_s: tuple[float, ...]
    measured: tuple[float, ...]
    simulated: tuple[float, ...]

    @property
    def errors(self) -> tuple[float, ...]:
        return tuple(abs(s - m) for s, m in zip(self.simulated, self.measured, strict=True))

    @property
    def mean_error(self) -> float:
        return fmean(self.errors)

    @property
    def max_error(self) -> float:
        return max(self.errors)


def _pooled(channels: Iterable[Comparison]) -> float:
    return fmean(error for channel in channels for error in channel.errors)


@dataclass(frozen=True, slots=True)
class Replay:
    """angles_deg is keyed by servo name as in the log, gyro_rad_s by body axis.

    gyro_rad_s is empty unless the robot stood free and the log has an IMU.
    """

    run: RecordedRun
    rig: Rig
    start_s: float
    end_s: float
    angles_deg: Mapping[str, Comparison]
    gyro_rad_s: Mapping[str, Comparison]
    physics: Mapping[str, object]

    @property
    def angle_error_deg(self) -> float:
        """Mean absolute error over every joint and reading."""
        return _pooled(self.angles_deg.values())

    @property
    def gyro_error_rad_s(self) -> float | None:
        """Mean absolute error over the three axes, or None without a gyro to compare."""
        return _pooled(self.gyro_rad_s.values()) if self.gyro_rad_s else None

    def save(self, root: str | Path | None = None) -> Path:
        """Write a new folder, by default under replays/ beside the run. Never edit the run."""
        root = self.run.folder.parent / "replays" if root is None else Path(root)
        folder = root / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        folder.mkdir(parents=True, exist_ok=False)
        channels = [(name, "deg", c) for name, c in self.angles_deg.items()]
        channels += [(f"gyro_{axis}", "rad/s", c) for axis, c in self.gyro_rad_s.items()]
        with (folder / "traces.csv").open("x", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow(("channel", "unit", "time_s", "measured", "simulated"))
            for name, unit, c in channels:
                rows = zip(c.time_s, c.measured, c.simulated, strict=True)
                writer.writerows((name, unit, *row) for row in rows)
        with (folder / "replay.json").open("x", encoding="utf-8") as out:
            info = {
                "run": self.run.folder.name,
                "source": self.run.source,
                "label": self.run.label,
                "rig": self.rig,
                "start_s": self.start_s,
                "end_s": self.end_s,
                "angle_error_deg": self.angle_error_deg,
                "gyro_error_rad_s": self.gyro_error_rad_s,
                "channels": {
                    name: {
                        "unit": unit,
                        "readings": len(c.time_s),
                        "mean_error": c.mean_error,
                        "max_error": c.max_error,
                    }
                    for name, unit, c in channels
                },
                "mujoco": self.physics,
            }
            json.dump(info, out, indent=2, allow_nan=False)
        with (folder / "report.html").open("x", encoding="utf-8") as out:
            out.write(report_html(self._report(folder.name)))
        return folder

    def _report(self, name: str) -> dict[str, object]:
        commands: dict[str, list[tuple[float, float | None]]] = defaultdict(list)
        for device, time_s, target in _commands(self.run):
            if self.start_s - SLACK_S <= time_s <= self.end_s + SLACK_S:
                commands[device].append((time_s, target))

        def graph(title: str, unit: str, c: Comparison, digits: int) -> dict[str, object]:
            series: dict[str, object] = {
                "Measured": list(zip(c.time_s, c.measured, strict=True)),
                "Simulated": list(zip(c.time_s, c.simulated, strict=True)),
            }
            if commands[title]:
                series["Command"] = commands[title]
            note = f"Mean error {c.mean_error:.{digits}f}, largest {c.max_error:.{digits}f}"
            return {"name": title, "unit": unit, "note": note, "series": series}

        graphs = [graph(device, "°", c, 3) for device, c in self.angles_deg.items()]
        for axis, c in self.gyro_rad_s.items():
            graphs.append(graph(f"Body rotation rate {axis}", "rad/s", c, 4))
        overall = f"Joints {self.angle_error_deg:.3f}° mean error"
        if self.gyro_error_rad_s is not None:
            overall += f"  ·  body rotation {self.gyro_error_rad_s:.4f} rad/s"
        return {
            "summary": {
                "source": self.run.source,
                "run": f"{self.run.folder.name}  /  replay {name}",
                "label": self.run.label,
                "status": "complete",
                "exception": None,
                "motors": {},
            },
            "samples": [],
            "incidents": [],
            "graphs": graphs,
            "window": None,
            "replay": overall,
        }


def _physics(run: RecordedRun) -> Mapping[str, Any]:
    """What the simulator saved with a MuJoCo run. Empty for any other log."""
    path = run.folder / "mujoco.json"
    if not path.is_file():
        return {}
    value = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError("mujoco.json: expected a JSON object")
    return value


def _servos(run: RecordedRun) -> dict[str, ServoConfig]:
    """Rebuild the logged mounting, limits and calibration of every servo."""
    rows: Any = run.settings["servos"]
    result: dict[str, ServoConfig] = {}
    try:
        for row in rows:
            profile, limits = row["profile"], row["profile"]["limit_profile"]
            values = profile.get("calibration")
            config = ServoConfig(
                row["servo_id"],
                row["zero_ticks"],
                row["direction"],
                row["name"],
                ActuatorProfile(
                    profile["name"],
                    None,
                    ActuatorLimitProfile(**limits),
                    calibration=CalibrationProfile(**values) if values else None,
                ),
            )
            result[config.name or f"sts-{config.servo_id}"] = config
    except (KeyError, TypeError) as exc:
        raise ValueError(f"profiles.json: incomplete servo setup ({exc})") from exc
    if len({c.profile.name for c in result.values()}) != len(result):
        raise ValueError("Two servos in this log drive the same joint")
    return result


def recorded_calibrations(run: RecordedRun) -> dict[str, CalibrationProfile]:
    """The simulation values saved with a run, keyed by joint. Assumptions, not measurements."""
    setup = _physics(run)
    # Runs before 0.7.0 only saved a shared delay.
    shared = CalibrationProfile(delay_ms=setup.get("delay_ms") or 0.0)
    result = {c.profile.name: c.profile.calibration or shared for c in _servos(run).values()}
    for joint, row in setup.get("joints", {}).items():
        if "calibration" in row:
            result[joint] = CalibrationProfile(**row["calibration"])
    return result


def _commands(run: RecordedRun) -> Iterable[tuple[str, float, float | None]]:
    """Every acknowledged target in logged order. None is a stop."""
    for event in run.events:
        data = event.data
        if event.kind is Kind.COMMANDED and isinstance(data, Motion):
            yield data.device, data.time_s, data.target_deg
        elif event.kind is Kind.STOPPED:
            yield data.device, data.time_s, None


def _rig(setup: Mapping[str, Any], requested: Rig | None) -> Rig:
    recorded: Rig | None = None
    if setup:
        if setup.get("pelvis") == "free":
            recorded = "free"
        elif setup.get("supported_v1"):
            recorded = "supported"
        elif setup.get("model") == "bench.xml":
            recorded = "bench"
        else:
            raise ValueError(f"Cannot replay a run recorded on {setup.get('model')}")
    if requested is not None and requested not in get_args(Rig):
        raise ValueError(f"Unknown rig {requested!r}. Use one of {', '.join(get_args(Rig))}")
    if recorded and requested and recorded != requested:
        raise ValueError(f"This run was recorded on the {recorded} rig, not {requested}")
    rig = requested or recorded
    if rig is None:
        raise ValueError(
            "The log does not say how the robot was mounted. "
            'Pass rig="free", "supported" or "bench"'
        )
    return rig


def _imu(run: RecordedRun, rig: Rig) -> tuple[IMUState, ...]:
    if rig != "free" or not run.imus:
        return ()
    if len(run.imus) > 1:
        raise ValueError(f"Expected one IMU in the log, found {', '.join(run.imus)}")
    samples = next(iter(run.imus.values()))
    if any(s.frame != "body" for s in samples):
        raise ValueError("Log the IMU in the body frame, x forward, y left and z up")
    return samples


def replay_run(
    run: RecordedRun,
    *,
    rig: Rig | None = None,
    calibrations: Mapping[str, CalibrationProfile] | None = None,
    start_s: float | None = None,
    end_s: float | None = None,
) -> Replay:
    """Simulate the same commands once, from the pose at start_s to end_s in log time.

    MuJoCo runs record their own rig. Name it for any other log. calibrations are keyed by
    V1 joint name and replace the values saved with the run, for example
    BipedConfig.calibrations. On the free rig all 12 joints must be in the log, and the
    robot must begin the window standing still with both feet flat on the floor.
    """
    rig = _rig(_physics(run), rig)
    servos = _servos(run)
    joints = {device: config.profile.name for device, config in servos.items()}
    if rig == "free" and (missing := set(JOINT_NAMES) - set(joints.values())):
        raise ValueError(f"A free replay needs all 12 joints. Missing {', '.join(sorted(missing))}")
    for device in servos:
        if not run.samples[device]:
            raise ValueError(f"No readings from {device}")
    gyro = _imu(run, rig)

    first = max(run.samples[d][0].time_s for d in servos)
    last = max(run.samples[d][-1].time_s for d in servos)
    start = first if start_s is None else start_s
    end = last if end_s is None else end_s
    if not first - SLACK_S <= start < end <= last + SLACK_S:
        raise ValueError(f"Choose a window between {first:.3f} and {last:.3f} s")
    begin: dict[str, ServoState] = {
        d: next(s for s in reversed(run.samples[d]) if s.time_s <= start + SLACK_S) for d in servos
    }
    if rig == "free":
        turning = next((s.gyro_rad_s for s in gyro if s.time_s >= start - SLACK_S), (0.0, 0.0, 0.0))
        if (
            max(abs(s.speed_deg_s) for s in begin.values()) > STILL_DEG_S
            or max(map(abs, turning)) > STILL_RAD_S
        ):
            raise ValueError(f"The robot is moving at {start:.3f} s. Start where it stands still")

    profiles = {**recorded_calibrations(run), **(calibrations or {})}
    if rig == "bench":
        profiles = {name: p for name, p in profiles.items() if name in joints.values()}

    with setup_mujoco(
        supported_v1=rig == "supported", free_v1=rig == "free", calibrations=profiles
    ) as sim:
        dt = float(sim.get_model().opt.timestep)
        held = {d: s.target_deg for d, s in begin.items()}
        actions: dict[int, list[tuple[str, float | None]]] = defaultdict(list)
        for device, time_s, target in _commands(run):
            if device not in servos or time_s > end + SLACK_S:
                continue
            if target is not None:
                # The servo receives a whole encoder tick, not the requested angle.
                config = servos[device]
                target = config.encoder.angle(config.goal_ticks(target))
            if time_s >= start - SLACK_S:
                # First physics step at or after the send.
                step = max(0, math.ceil((time_s - start - SLACK_S) / dt))
                actions[step].append((joints[device], target))
            elif time_s >= begin[device].time_s:
                held[device] = target

        readings: dict[int, list[ServoState]] = defaultdict(list)
        turns: dict[int, list[IMUState]] = defaultdict(list)
        for device in servos:
            for sample in run.samples[device]:
                if start - SLACK_S <= sample.time_s <= end + SLACK_S:
                    readings[round((sample.time_s - start) / dt)].append(sample)
        for state in gyro:
            if start - SLACK_S <= state.time_s <= end + SLACK_S:
                turns[round((state.time_s - start) / dt)].append(state)

        sim.place(
            {joints[d]: s.position_deg for d, s in begin.items()},
            {joints[d]: s.speed_deg_s for d, s in begin.items()},
            {joints[d]: target for d, target in held.items() if target is not None},
        )
        if rig == "supported":
            for joint in set(JOINT_NAMES) - set(joints.values()):
                sim.set_target_deg(joint, 0.0)

        angles: dict[str, list[tuple[float, float, float]]] = {d: [] for d in servos}
        rates: dict[str, list[tuple[float, float, float]]] = {a: [] for a in "xyz" if turns}
        now = 0
        for step in sorted(actions.keys() | readings.keys() | turns.keys()):
            if step > now:
                sim.step((step - now) * dt)
                now = step
            for sample in readings.get(step, ()):
                encoder = servos[sample.device].encoder
                seen = encoder.angle(encoder.ticks(sim.position_deg(joints[sample.device])))
                angles[sample.device].append((sample.time_s, sample.position_deg, seen))
            if step in turns:
                _, simulated = sim.read_imu()
                for state in turns[step]:
                    for i, axis in enumerate("xyz"):
                        rates[axis].append((state.time_s, state.gyro_rad_s[i], simulated[i]))
            for joint, target in actions.get(step, ()):
                if target is None:
                    sim.stop(joint)
                else:
                    sim.set_target_deg(joint, target)
        physics = sim.summary()

    def compare(rows: list[tuple[float, float, float]]) -> Comparison:
        time_s, measured, simulated = zip(*rows, strict=True)
        return Comparison(time_s, measured, simulated)

    silent = [device for device, rows in angles.items() if not rows]
    if silent:
        raise ValueError(f"No readings from {', '.join(silent)} in this window")
    return Replay(
        run=run,
        rig=rig,
        start_s=start,
        end_s=end,
        angles_deg={device: compare(rows) for device, rows in angles.items()},
        gyro_rad_s={axis: compare(rows) for axis, rows in rates.items()},
        physics=physics,
    )
