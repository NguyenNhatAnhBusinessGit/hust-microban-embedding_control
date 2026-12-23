"""Optional desktop initializer. Connect servo signals and plots for one run.

The runtime still owns sampling, dispatch and clock advancement. This context
owns the physics session, bridge and run metadata, including on interruption.
"""

import json
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
from functools import partial
from pathlib import Path

from microban_sim import DriveSample, MuJoCoTransport, setup_mujoco

from CoreService import RobotRuntime

from .robot import build


@contextmanager
def mujoco_bench(
    runtime: RobotRuntime, *, model: Path | None = None, delay_ms: int = 0
) -> Iterator[None]:
    with ExitStack() as stack:
        sim = stack.enter_context(setup_mujoco(model, delay_ms=delay_ms))
        robot = build(transport_factory=partial(MuJoCoTransport, sim))
        bridge = robot.sim
        if not isinstance(bridge, MuJoCoTransport):
            raise TypeError("Expected a MuJoCo transport")
        stack.callback(bridge.close)
        for device in robot.devices:
            stack.callback(device.close)

        # By default V1 profiles supply MJCF joint names. Give sync_servo a second
        # argument to map a different profile to a custom hinge.
        for motor in robot.motors:
            bridge.sync_servo(motor)

        torque = runtime.graphs.create_graph("Applied torque (simulated)", unit="N·m")
        target = runtime.graphs.create_graph("Target after delay", unit="°")
        clipped = runtime.graphs.create_graph("Time clipped in preceding tick", unit="ms")
        previous: dict[str, float] = {}

        def plot(sample: DriveSample) -> None:
            if sample.target_deg is not None and sample.target_since_s is not None:
                # Keep a sharp edge at the physics substep where a delayed target changed.
                last = previous.get(sample.joint)
                if last != sample.target_deg:
                    if last is not None:
                        target.add_value(sample.target_since_s, last, series=sample.joint)
                    target.add_value(sample.target_since_s, sample.target_deg, series=sample.joint)
                    previous[sample.joint] = sample.target_deg
                target.add_value(sample.time_s, sample.target_deg, series=sample.joint)
            torque.add_value(sample.time_s, sample.torque_nm, series=sample.joint)
            clipped.add_value(sample.time_s, sample.clipped_ms, series=sample.joint)

        sim.stepped.connect(plot)
        runtime.load_init(lambda: robot)
        try:
            yield
        finally:
            if runtime.folder is not None:
                with (runtime.folder / "mujoco.json").open("x", encoding="utf-8") as out:
                    json.dump(sim.summary(), out, indent=2, allow_nan=False)
