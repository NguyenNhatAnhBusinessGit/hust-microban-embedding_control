"""Read and check a LEAPP export folder. Nothing here runs the network.

The YAML written by the exporter is the only source of joint order, rate and
meaning. A port this robot cannot supply or use is refused, never guessed.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

Role = Literal[
    "joint_pos", "joint_vel", "orientation", "gyro", "command", "state", "target", "kp", "kd"
]

_INPUTS: dict[str, Role] = {
    "state:robot:joint_pos": "joint_pos",
    "state:robot:joint_vel": "joint_vel",
    "state:robot:root_quat_w": "orientation",
    "state:robot:root_ang_vel_b": "gyro",
    "command:base_velocity": "command",
}
_OUTPUTS: dict[str, Role] = {
    "write:robot:set_joint_position_target_index": "target",
    "write:robot:write_joint_stiffness_to_sim_index": "kp",
    "write:robot:write_joint_damping_to_sim_index": "kd",
}
# The numbers this library supplies, in this order. The export may order them differently.
_COMPONENTS: dict[Role, tuple[str, ...]] = {
    "orientation": ("x", "y", "z", "w"),
    "gyro": ("x", "y", "z"),
    "command": ("x", "y", "yaw"),
}
_ALIASES: dict[Role, dict[str, str]] = {
    "orientation": {"qx": "x", "qy": "y", "qz": "z", "qw": "w"},
    "gyro": {f"{prefix}_{a}": a for prefix in ("angular", "ang_vel") for a in "xyz"},
    "command": {"lin_vel_x": "x", "lin_vel_y": "y", "ang_vel_z": "yaw", "angular_z": "yaw"},
}


class PolicyError(ValueError):
    """The policy cannot be used safely as it is."""


@dataclass(frozen=True, slots=True)
class Port:
    """One tensor of the model. Labels are joint names or components, in tensor order."""

    name: str
    role: Role
    shape: tuple[int, ...]
    labels: tuple[str, ...] = ()

    @property
    def size(self) -> int:
        return math.prod(self.shape)


@dataclass(frozen=True, slots=True)
class PolicySpec:
    """What one export needs and produces. Angles are rad and speeds rad/s."""

    name: str
    rate_hz: int
    inputs: tuple[Port, ...]
    outputs: tuple[Port, ...]
    feedback: tuple[tuple[str, str], ...]  # (output, the state input it becomes next tick)
    model: Path
    sha256: str
    initial_values: Path | None

    @property
    def joints(self) -> tuple[str, ...]:
        """The commanded joints, in the order of the policy's output."""
        return next(port.labels for port in self.outputs if port.role == "target")


def _mapping(value: object, where: str) -> dict[str, object]:
    if not isinstance(value, dict):
        raise PolicyError(f"{where}: expected a mapping")
    return value


def _strings(value: object, where: str) -> list[str]:
    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
        raise PolicyError(f"{where}: expected a list of names")
    return value


def _inside(folder: Path, value: object, where: str) -> Path:
    if not isinstance(value, str):
        raise PolicyError(f"{where}: missing a file name")
    path = (folder / value).resolve()
    if not path.is_relative_to(folder):
        raise PolicyError(f"{where}: {value} is outside the policy folder")
    if not path.is_file():
        raise PolicyError(f"{where}: missing file {value}")
    return path


def _labels(row: dict[str, object], name: str) -> tuple[str, ...]:
    """Names of the last dimension, from current axes or the older element_names."""
    axes = row.get("axes")
    names: object = None
    if isinstance(axes, list) and axes and isinstance(axes[-1], dict):
        names = axes[-1].get("names")
    if names is None:
        names = row.get("element_names")
        if isinstance(names, list) and names and isinstance(names[-1], list):
            names = names[-1]
    return () if names is None else tuple(_strings(names, f"Labels of {name}"))


def _port(row: dict[str, object], role: Role) -> Port:
    name, shape = str(row["name"]), row.get("shape")
    if row.get("dtype") != "float32":
        raise PolicyError(f"{name}: expected float32 numbers, got {row.get('dtype')}")
    if not isinstance(shape, list) or not all(type(n) is int and n > 0 for n in shape):
        raise PolicyError(f"{name}: expected a fixed shape, got {shape}")
    port = Port(name, role, tuple(shape), _labels(row, name))
    if role == "state":
        return port
    if port.size != port.shape[-1]:
        raise PolicyError(f"{name}: export the policy for one robot, not shape {shape}")
    known = _COMPONENTS.get(role)
    if known is None:
        if len(port.labels) != port.size or len(set(port.labels)) != port.size:
            raise PolicyError(f"{name}: needs one unique joint name per number")
        return port
    labels = tuple(_ALIASES[role].get(label, label) for label in port.labels)
    if not labels and role != "orientation":
        labels = known  # Always x, y, z. Quaternions exist in two orders, so never assume.
    if len(labels) != port.size or set(labels) != set(known):
        raise PolicyError(f"{name}: expected components {', '.join(known)}, got {port.labels}")
    return Port(name, role, port.shape, labels)


def _ports(
    rows: object, external: set[str], roles: dict[str, Role], direction: str
) -> tuple[Port, ...]:
    if not isinstance(rows, list):
        raise PolicyError(f"Missing the policy's {direction}s")
    ports: list[Port] = []
    for item in rows:
        row = _mapping(item, direction)
        name = row.get("name")
        if not isinstance(name, str):
            raise PolicyError(f"An {direction} has no name")
        if name not in external:
            ports.append(_port(row, "state"))
            continue
        connection = row.get("isaaclab_connection")
        if not isinstance(connection, str) or connection not in roles:
            raise PolicyError(
                f"The robot has no match for {direction} {name} "
                f"({connection or 'no connection given'})"
            )
        ports.append(_port(row, roles[connection]))
    names = [p.name for p in ports]
    used = [p.role for p in ports if p.role != "state"]
    if len(set(names)) != len(names) or len(set(used)) != len(used):
        raise PolicyError(f"Two {direction}s share a name or a meaning")
    if external - set(names):
        raise PolicyError(f"Unknown {direction}s: {sorted(external - set(names))}")
    return tuple(ports)


def _find_yaml(folder: Path) -> tuple[Path, dict[str, object]]:
    import yaml

    found: list[tuple[Path, dict[str, object]]] = []
    for path in sorted(folder.glob("*.yaml")):
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8"))
        except (yaml.YAMLError, UnicodeDecodeError) as exc:
            raise PolicyError(f"{path.name} is not readable YAML: {exc}") from exc
        if isinstance(data, dict) and {"models", "pipeline"} <= data.keys():
            found.append((path, data))
    if len(found) != 1:
        raise PolicyError(f"Expected one LEAPP YAML in {folder}, found {len(found)}")
    return found[0]


def _feedback(
    pipeline: dict[str, object], node: str, inputs: tuple[Port, ...], outputs: tuple[Port, ...]
) -> tuple[tuple[str, str], ...]:
    sources = {f"{node}/{p.name}": p for p in outputs}
    targets = {f"{node}/{p.name}": p for p in inputs if p.role == "state"}
    pairs: list[tuple[str, str]] = []
    for source, names in _mapping(pipeline.get("feedback_flow") or {}, "feedback_flow").items():
        for target in _strings(names, "feedback_flow"):
            if source not in sources or target not in targets:
                raise PolicyError(f"Broken feedback link {source} -> {target}")
            if sources[source].shape != targets[target].shape:
                raise PolicyError(f"Feedback link {source} -> {target} changes shape")
            pairs.append((sources[source].name, targets[target].name))
    fed = [target for _, target in pairs]
    if sorted(fed) != sorted(p.name for p in targets.values()):
        raise PolicyError("Every internal input needs exactly one feedback link")
    return tuple(pairs)


def read_bundle(folder: str | Path) -> PolicySpec:
    """Check everything that can be checked without running the model."""
    folder = Path(folder).resolve()
    if not folder.is_dir():
        raise PolicyError(f"No policy folder at {folder}")
    path, data = _find_yaml(folder)
    models = _mapping(data["models"], "models")
    pipeline = _mapping(data["pipeline"], "pipeline")
    if len(models) != 1:
        raise PolicyError(f"Expected one model in {path.name}, found {len(models)}")
    ((node, value),) = models.items()
    model = _mapping(value, node)
    params = _mapping(model.get("parameters"), "parameters")
    if params.get("backend") != "onnx":
        raise PolicyError(f"Export the policy as ONNX, not {params.get('backend')}")

    def external(key: str) -> set[str]:
        section = _mapping(pipeline.get(key), f"pipeline {key}")
        if set(section) - {node}:
            raise PolicyError(f"pipeline {key}: unknown model {sorted(set(section) - {node})}")
        return set(_strings(section.get(node, []), f"pipeline {key}"))

    inputs = _ports(model.get("inputs"), external("inputs"), _INPUTS, "input")
    outputs = _ports(model.get("outputs"), external("outputs"), _OUTPUTS, "output")
    if not any(p.role == "target" for p in outputs):
        raise PolicyError("The policy does not output joint position targets")
    configs = _mapping(pipeline.get("configs") or {}, "configs")
    rate = configs.get("frequency")
    if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate):
        raise PolicyError("The export does not say how often the policy runs")
    # Isaac Lab computes 1 / (dt * decimation), so allow rounding noise only.
    if round(rate) < 1 or not math.isclose(rate, round(rate), rel_tol=1e-6):
        raise PolicyError(f"Expected a whole number of steps per second, got {rate}")
    onnx = _inside(folder, params.get("model_path"), "model_path")
    digest = hashlib.sha256(onnx.read_bytes()).hexdigest()
    expected = params.get("sha256sum")
    if expected is not None and expected != digest:
        raise PolicyError(f"{onnx.name} does not match its checksum. Copy the policy again")
    initial = pipeline.get("initial_values")
    return PolicySpec(
        name=folder.name,
        rate_hz=round(rate),
        inputs=inputs,
        outputs=outputs,
        feedback=_feedback(pipeline, node, inputs, outputs),
        model=onnx,
        sha256=digest,
        initial_values=_inside(folder, initial, "initial_values") if initial else None,
    )
