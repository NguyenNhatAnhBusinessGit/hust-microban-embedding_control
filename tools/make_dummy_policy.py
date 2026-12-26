"""Write a stand-in policy with the files and layout of an Isaac Lab 3.x LEAPP export.

    python -m tools.make_dummy_policy policies/dummy_v1

The network has a realistic size but its last layer is zero, so it always asks for the
default pose. Use it to test loading and timing. It cannot balance. The ONNX file is
encoded here directly, so making one needs no extra package.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from collections.abc import Sequence
from pathlib import Path
from typing import TYPE_CHECKING

from assemblies.config import JOINT_NAMES
from equations import CalibrationProfile

if TYPE_CHECKING:
    import numpy as np
    from numpy.typing import NDArray

# A slightly bent stance in rad. Isaac Lab orders joints its own way, so this order is
# deliberately not the robot's.
STANCE = {"Hip_Pitch": -0.10, "Knee_Pitch": 0.20, "Ankle_Pitch": -0.10}
POLICY_JOINTS = tuple(sorted(JOINT_NAMES, key=lambda name: name[2:] + name[0]))
ACTION_SCALE = 0.5
HIDDEN = (256, 128, 128)


def default_pose() -> dict[str, float]:
    return {n: next((v for k, v in STANCE.items() if n.endswith(k)), 0.0) for n in POLICY_JOINTS}


# Minimal protobuf encoding of the ONNX messages used below.
def _varint(value: int) -> bytes:
    out = bytearray()
    while value > 127:
        out.append(value & 127 | 128)
        value >>= 7
    return bytes((*out, value))


def _int(field: int, value: int) -> bytes:
    return _varint(field << 3) + _varint(value)


def _bytes(field: int, value: bytes | str) -> bytes:
    raw = value.encode() if isinstance(value, str) else value
    return _varint(field << 3 | 2) + _varint(len(raw)) + raw


def tensor(name: str, value: NDArray[np.generic]) -> bytes:
    kind = {"float32": 1, "int64": 7}[value.dtype.name]
    dims = b"".join(_int(1, n) for n in value.shape)
    return dims + _int(2, kind) + _bytes(8, name) + _bytes(9, value.tobytes())


def node(op: str, inputs: Sequence[str], output: str, **integers: int) -> bytes:
    raw = b"".join(_bytes(1, name) for name in inputs) + _bytes(2, output) + _bytes(4, op)
    for name, value in integers.items():
        raw += _bytes(5, _bytes(1, name) + _int(3, value) + _int(20, 2))
    return raw


def _value(name: str, shape: Sequence[int]) -> bytes:
    dims = b"".join(_bytes(1, _int(1, n)) for n in shape)
    return _bytes(1, name) + _bytes(2, _bytes(1, _int(1, 1) + _bytes(2, dims)))


def onnx_model(
    nodes: Sequence[bytes],
    constants: dict[str, NDArray[np.generic]],
    inputs: dict[str, tuple[int, ...]],
    outputs: dict[str, tuple[int, ...]],
) -> bytes:
    graph = b"".join(_bytes(1, n) for n in nodes) + _bytes(2, "policy")
    graph += b"".join(_bytes(5, tensor(name, value)) for name, value in constants.items())
    graph += b"".join(_bytes(11, _value(*item)) for item in inputs.items())
    graph += b"".join(_bytes(12, _value(*item)) for item in outputs.items())
    return _int(1, 8) + _bytes(2, "microban") + _bytes(7, graph) + _bytes(8, _int(2, 18))


def dummy_model(
    *, bias: Sequence[float] | None = None, memory: float = 0.0, weight: float = 0.0
) -> bytes:
    """Build the network. The options make misbehaving policies for tests.

    bias adds to each raw action, memory feeds the last action back and weight scales a
    random output layer so that the sensors matter.
    """
    import numpy as np

    count = len(POLICY_JOINTS)
    rng = np.random.default_rng(0)
    c: dict[str, NDArray[np.generic]] = {}
    n: list[bytes] = []

    def const(name: str, value: object) -> str:
        c[name] = np.array(value, np.float32)
        return name

    # Gravity in the pelvis frame from x, y, z, w, as Isaac Lab bakes it into an export.
    for i, axis in enumerate("xyzw"):
        c[f"i{axis}"] = np.array([i], np.int64)
        n.append(node("Gather", ("root_quat_w", f"i{axis}"), axis, axis=1))
    const("two", 2.0), const("one", 1.0)
    for a, b in ("wy", "xz", "yz", "wx", "xx", "yy"):
        n.append(node("Mul", (a, b), a + b))
    n += [
        node("Sub", ("wy", "xz"), "gx0"),
        node("Mul", ("gx0", "two"), "gx"),
        node("Add", ("yz", "wx"), "gy0"),
        node("Mul", ("gy0", "two"), "gy1"),
        node("Neg", ("gy1",), "gy"),
        node("Add", ("xx", "yy"), "gz0"),
        node("Mul", ("gz0", "two"), "gz1"),
        node("Sub", ("gz1", "one"), "gz"),
        node("Sub", ("joint_pos", const("pose", [list(default_pose().values())])), "relative"),
        node(
            "Concat",
            (
                "root_ang_vel_b",
                "gx",
                "gy",
                "gz",
                "base_velocity",
                "relative",
                "joint_vel",
                "last_action",
            ),
            "h0",
            axis=1,
        ),
    ]
    size = 9 + 3 * count
    for i, width in enumerate(HIDDEN):
        const(f"w{i}", rng.normal(0, size**-0.5, (size, width)))
        const(f"b{i}", np.zeros(width))
        n.append(node("Gemm", (f"h{i}", f"w{i}", f"b{i}"), f"g{i}"))
        n.append(node("Elu", (f"g{i}",), f"h{i + 1}"))
        size = width
    last = len(HIDDEN)
    const("wo", weight * rng.normal(0, size**-0.5, (size, count)))
    const("bo", np.zeros(count) if bias is None else bias)
    n += [
        node("Gemm", (f"h{last}", "wo", "bo"), "raw"),
        node("Mul", ("last_action", const("memory", memory)), "kept"),
        node("Add", ("raw", "kept"), "last_action_out"),
        node("Mul", ("last_action_out", const("scale", ACTION_SCALE)), "scaled"),
        node("Add", ("scaled", "pose"), "joint_pos_target"),
    ]
    gains = CalibrationProfile()
    for name, value in (("kp", gains.kp_nm_rad), ("kd", gains.kd_nm_s_rad)):
        n.append(node("Identity", (const(f"{name}0", [[value] * count]),), f"{name}_gains"))
    return onnx_model(
        n,
        c,
        {
            "joint_pos": (1, count),
            "joint_vel": (1, count),
            "root_quat_w": (1, 4),
            "root_ang_vel_b": (1, 3),
            "base_velocity": (1, 3),
            "last_action": (1, count),
        },
        {
            "joint_pos_target": (1, count),
            "last_action_out": (1, count),
            "kp_gains": (1, count),
            "kd_gains": (1, count),
        },
    )


def write_dummy(folder: Path, model: bytes | None = None, *, rate_hz: float = 50.0) -> Path:
    """Create a new policy folder. An existing one is never overwritten."""
    import numpy as np
    import yaml
    from safetensors.numpy import save_file

    raw = dummy_model() if model is None else model
    joints = list(POLICY_JOINTS)

    def port(name: str, labels: list[str], connection: str | None = None) -> dict[str, object]:
        row: dict[str, object] = {
            "name": name,
            "dtype": "float32",
            "shape": [1, len(labels)],
            "type": "tensor",
            "axes": [{"kind": "system"}, {"kind": "element", "names": list(labels)}],
        }
        return row if connection is None else {**row, "isaaclab_connection": connection}

    write = "write:robot:"
    inputs = [
        port("joint_pos", joints, "state:robot:joint_pos"),
        port("joint_vel", joints, "state:robot:joint_vel"),
        port("root_quat_w", ["qx", "qy", "qz", "qw"], "state:robot:root_quat_w"),
        port(
            "root_ang_vel_b", ["angular_x", "angular_y", "angular_z"], "state:robot:root_ang_vel_b"
        ),
        port("base_velocity", ["x", "y", "angular_z"], "command:base_velocity"),
        port("last_action", joints),
    ]
    outputs = [
        port("joint_pos_target", joints, write + "set_joint_position_target_index"),
        port("last_action_out", joints),
        port("kp_gains", joints, write + "write_joint_stiffness_to_sim_index"),
        port("kd_gains", joints, write + "write_joint_damping_to_sim_index"),
    ]
    description = {
        "models": {
            "policy": {
                "inputs": inputs,
                "outputs": outputs,
                "parameters": {
                    "backend": "onnx",
                    "model_path": "policy.onnx",
                    "sha256sum": hashlib.sha256(raw).hexdigest(),
                },
            }
        },
        "pipeline": {
            "data_flow": {},
            "feedback_flow": {"policy/last_action_out": ["policy/last_action"]},
            "inputs": {"policy": [p["name"] for p in inputs if "isaaclab_connection" in p]},
            "outputs": {"policy": [p["name"] for p in outputs if "isaaclab_connection" in p]},
            "initial_values": "initial_values.safetensors",
            "configs": {"frequency": rate_hz},
            "description": "Dummy policy. Holds the default pose and cannot balance.",
        },
    }
    folder.mkdir(parents=True)
    (folder / "policy.onnx").write_bytes(raw)
    save_file(
        {"policy/last_action": np.zeros((1, len(joints)), np.float32)},
        folder / "initial_values.safetensors",
    )
    with (folder / "policy.yaml").open("w", encoding="utf-8", newline="\n") as out:
        yaml.safe_dump(description, out, sort_keys=False)
    with (folder / "start_pose.json").open("w", encoding="utf-8", newline="\n") as out:
        json.dump(default_pose(), out, indent=2)
        out.write("\n")
    return folder


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="New folder to create")
    print("Wrote", write_dummy(parser.parse_args().folder))


if __name__ == "__main__":
    main()
