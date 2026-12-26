"""One loaded policy. It knows nothing about servos, time or the runtime."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from microban_control import Vec3

from .bundle import PolicyError, PolicySpec, Port, read_bundle

if TYPE_CHECKING:
    import numpy as np
    from numpy.typing import NDArray

START_POSE = "start_pose.json"


@dataclass(frozen=True, slots=True)
class PolicyInput:
    """One moment in Isaac Lab's units. Orientation is pelvis to world, x y z w."""

    joint_pos: Mapping[str, float]  # rad
    joint_vel: Mapping[str, float]  # rad/s
    orientation_xyzw: tuple[float, float, float, float]
    gyro_rad_s: Vec3  # pelvis axes
    command: Vec3 = (0.0, 0.0, 0.0)  # forward m/s, left m/s, turn rad/s


def _start_pose(folder: Path, joints: tuple[str, ...]) -> dict[str, float] | None:
    path = folder / START_POSE
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except ValueError as exc:
        raise PolicyError(f"{START_POSE}: {exc}") from exc
    if not isinstance(data, dict) or set(data) != set(joints):
        raise PolicyError(f"{START_POSE} must give one angle in rad for each policy joint")
    if not all(type(v) in (int, float) and math.isfinite(v) for v in data.values()):
        raise PolicyError(f"{START_POSE} has an angle that is not a number")
    return {name: float(data[name]) for name in joints}


class Policy:
    """Give it one PolicyInput per tick. It remembers only the exported feedback state."""

    def __init__(self, spec: PolicySpec) -> None:
        try:
            import onnxruntime as ort
        except ImportError as exc:
            raise ImportError(
                'Policy support unavailable. Install with python -m pip install -e ".[policy]"'
            ) from exc
        self.spec = spec
        options = ort.SessionOptions()
        # One thread gives steadier timing for a small network. LEAPP checks its exports at
        # the basic level, because higher levels can change results.
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_BASIC
        try:
            self._session = ort.InferenceSession(
                str(spec.model), options, providers=["CPUExecutionProvider"]
            )
        except Exception as exc:  # ONNX Runtime has no public base class for load errors.
            raise PolicyError(f"Cannot open {spec.model.name}: {exc}") from exc
        self._feeds = self._bind(spec.inputs, self._session.get_inputs(), "inputs")
        self._fetch = self._bind(spec.outputs, self._session.get_outputs(), "outputs")
        self._initial = self._load_state()
        self._state = dict(self._initial)
        self._target = next(p for p in spec.outputs if p.role == "target")
        self.start_pose = _start_pose(spec.model.parent, spec.joints)
        self.gains = self._read_gains()
        self.reset()

    @classmethod
    def load(cls, folder: str | Path) -> Policy:
        """Open one LEAPP export folder. Nothing moves and no device is touched."""
        try:
            import safetensors.numpy  # noqa: F401
            import yaml  # noqa: F401
        except ImportError as exc:
            raise ImportError(
                'Policy support unavailable. Install with python -m pip install -e ".[policy]"'
            ) from exc
        return cls(read_bundle(folder))

    @staticmethod
    def _bind(ports: tuple[Port, ...], nodes: list[Any], direction: str) -> dict[str, str]:
        """Match YAML ports to model tensors by name, or by position as LEAPP itself does."""
        names = [node.name for node in nodes]
        if len(names) != len(ports):
            raise PolicyError(f"The model has {len(names)} {direction}, the YAML {len(ports)}")
        if set(names) != {p.name for p in ports}:
            pairs = dict(zip((p.name for p in ports), names, strict=True))
        else:
            pairs = {name: name for name in names}
        shapes = {node.name: tuple(node.shape) for node in nodes}
        for port in ports:
            actual = shapes[pairs[port.name]]
            if len(actual) != len(port.shape) or any(
                type(a) is int and a != b for a, b in zip(actual, port.shape, strict=True)
            ):
                raise PolicyError(f"{port.name}: YAML says {port.shape}, the model says {actual}")
        return pairs

    def _load_state(self) -> dict[str, NDArray[np.float32]]:
        import numpy as np

        ports = {p.name: p for p in self.spec.inputs if p.role == "state"}
        state = {name: np.zeros(p.shape, np.float32) for name, p in ports.items()}
        if self.spec.initial_values is None:
            return state
        from safetensors import SafetensorError
        from safetensors.numpy import load_file

        try:
            values = load_file(self.spec.initial_values)
        except SafetensorError as exc:
            raise PolicyError(f"Cannot read {self.spec.initial_values.name}: {exc}") from exc
        for key, value in values.items():
            name = key.rpartition("/")[2]
            if name not in ports or value.shape != ports[name].shape:
                raise PolicyError(f"Starting value {key} does not match the policy")
            if value.dtype != np.float32 or not np.isfinite(value).all():
                raise PolicyError(f"Starting value {key} is not a finite float32 array")
            state[name] = value
        return state

    def _read_gains(self) -> dict[str, tuple[float | None, float | None]]:
        """Stiffness (N·m/rad) and damping (N·m·s/rad) used in training, if exported."""
        ports = [p for p in self.spec.outputs if p.role in ("kp", "kd")]
        if not ports:
            return {}
        level = {label: 0.0 for port in self.spec.inputs for label in port.labels}
        self._state = dict(self._initial)
        outputs = self._run(PolicyInput(level, level, (0, 0, 0, 1), (0, 0, 0)))
        found: dict[str, dict[str, float]] = {}
        for port in ports:
            values = outputs[port.name].reshape(-1).tolist()
            found[port.role] = dict(zip(port.labels, values, strict=True))
        kp, kd = found.get("kp", {}), found.get("kd", {})
        return {name: (kp.get(name), kd.get(name)) for name in self.spec.joints}

    def reset(self) -> None:
        """Forget the last run. Call it right before the first step."""
        self._state = dict(self._initial)

    def _values(self, port: Port, now: PolicyInput) -> list[float]:
        if port.role in ("joint_pos", "joint_vel"):
            source = now.joint_pos if port.role == "joint_pos" else now.joint_vel
            return [source[joint] for joint in port.labels]
        parts: dict[str, float]
        if port.role == "orientation":
            parts = dict(zip("xyzw", now.orientation_xyzw, strict=True))
        elif port.role == "gyro":
            parts = dict(zip("xyz", now.gyro_rad_s, strict=True))
        else:
            parts = dict(zip(("x", "y", "yaw"), now.command, strict=True))
        return [parts[label] for label in port.labels]

    def _run(self, now: PolicyInput) -> dict[str, NDArray[np.float32]]:
        import numpy as np

        feeds: dict[str, NDArray[np.float32]] = {}
        for port in self.spec.inputs:
            if port.role == "state":
                value = self._state[port.name]
            else:
                value = np.array(self._values(port, now), np.float32).reshape(port.shape)
                if not np.isfinite(value).all():
                    raise PolicyError(f"Input {port.name} is not a finite number")
            feeds[self._feeds[port.name]] = value
        names = [p.name for p in self.spec.outputs]
        values = self._session.run([self._fetch[name] for name in names], feeds)
        return dict(zip(names, values, strict=True))

    def step(self, now: PolicyInput) -> dict[str, float]:
        """Run the network once. Return the target angle of each joint in rad."""
        import numpy as np

        outputs = self._run(now)
        for port in self.spec.outputs:
            # A bad internal state would only show up as a bad target one tick later.
            if not np.isfinite(outputs[port.name]).all():
                raise PolicyError(f"Policy {self.spec.name} returned a bad number in {port.name}")
        self._state = {target: outputs[source] for source, target in self.spec.feedback}
        targets = outputs[self._target.name].reshape(-1).tolist()
        return dict(zip(self._target.labels, targets, strict=True))
