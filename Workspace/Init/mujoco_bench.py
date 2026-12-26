"""Optional desktop initializer. Connect servo signals and plots for one run.

The runtime still owns sampling, dispatch and clock advancement. This context
owns the physics session, bridge and run metadata, including on interruption.
"""

import csv
import json
from collections.abc import Callable, Iterator
from contextlib import ExitStack, contextmanager
from dataclasses import asdict, astuple, fields, replace
from functools import partial
from pathlib import Path

from assemblies import BipedalRigidBody, BipedConfig
from microban_control import IMU, V1_RIGHT_KNEE, Encoder, IMUState, ServoBus, Vec3
from microban_sim import DriveSample, MuJoCoSimulation, MuJoCoTransport, setup_mujoco

from CoreService import RobotContext, RobotRuntime

from .robot import build

DEFAULT_BIPED = (
    Path(__file__).resolve().parents[1] / "Dictionaires" / "default_bipedal_configurations.json"
)


def _build_biped(sim: MuJoCoSimulation, config: BipedConfig) -> RobotContext:
    bridge = MuJoCoTransport(sim, tuple(c.servo_id for c in config.servos))
    bus = ServoBus(bridge)
    body = BipedalRigidBody(config, bus, clock=sim.now, inertia=sim.body_inertia)
    knee = body.right.knee.pitch
    return RobotContext(
        bridge,
        bus,
        knee,
        body.left.ankle.roll,
        Encoder("knee-encoder", knee.config.encoder, clock=sim.now),
        IMU("pelvis-imu", clock=sim.now),
        body=body,
        read_orientation=sim.read_orientation,
    )


def _imu_source(sim: MuJoCoSimulation, imu: IMU) -> Callable[[], tuple[Vec3, Vec3]]:
    """Saturate at the sensor's range, as the real chip does when the robot hits the floor."""

    def clip(v: Vec3, limit: float) -> Vec3:
        x, y, z = (max(-limit, min(limit, value)) for value in v)
        return x, y, z

    def read() -> tuple[Vec3, Vec3]:
        accel, gyro = sim.read_imu()
        return clip(accel, imu.profile.max_accel_m_s2), clip(gyro, imu.profile.max_gyro_rad_s)

    return read


def _plot_imu(runtime: RobotRuntime, imu: IMU) -> None:
    rate = runtime.graphs.create_graph("Body rotation rate (IMU)", unit="rad/s")
    accel = runtime.graphs.create_graph("Body acceleration (IMU)", unit="m/s²")

    def plot(sample: IMUState) -> None:
        for axis, turn, push in zip("xyz", sample.gyro_rad_s, sample.accel_m_s2, strict=True):
            rate.add_value(sample.time_s, turn, series=axis)
            accel.add_value(sample.time_s, push, series=axis)

    imu.sampled.connect(plot)


@contextmanager
def mujoco_bench(
    runtime: RobotRuntime,
    *,
    model: Path | None = None,
    delay_ms: int = 0,
    supported_v1: bool = False,
    biped: BipedConfig | None = None,
    free_pelvis: bool = False,
) -> Iterator[MuJoCoSimulation]:
    if free_pelvis and biped is None:
        raise ValueError("A free pelvis needs all 12 joints under control")
    if biped is not None:
        supported_v1 = not free_pelvis
        if delay_ms:
            raise ValueError("Set delay_ms on biped profiles, not twice")
    with ExitStack() as stack:
        sim = stack.enter_context(
            setup_mujoco(model, delay_ms=delay_ms, supported_v1=supported_v1, free_v1=free_pelvis)
        )
        # The gravity-loaded 30° step settles about 0.6° short under the V1 PD model.
        # Use the lab's 1° endpoint criterion only for the simulated V1 knee.
        robot = (
            _build_biped(sim, biped)
            if biped is not None
            else build(
                transport_factory=partial(MuJoCoTransport, sim),
                knee_profile=replace(V1_RIGHT_KNEE, tolerance_deg=1.0),
            )
        )
        if sim.has_imu:
            robot = replace(robot, read_imu=_imu_source(sim, robot.imu))
        if free_pelvis:
            _plot_imu(runtime, robot.imu)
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

        controlled = {motor.profile.name for motor in robot.motors}
        held: list[str] = []
        if supported_v1:
            scene = sim.get_model()
            for i in range(scene.njnt):
                name = scene.joint(i).name
                if name not in controlled:
                    sim.set_target_deg(name, 0.0)
                    held.append(name)

        torque = runtime.graphs.create_graph("Applied torque (simulated)", unit="N·m")
        target = runtime.graphs.create_graph("Target after delay", unit="°")
        effective = runtime.graphs.create_graph("Target after backlash", unit="°")
        requested = runtime.graphs.create_graph("Requested torque (simulated)", unit="N·m")
        clipped = runtime.graphs.create_graph("Time clipped in preceding tick", unit="ms")
        previous: dict[str, float] = {}
        samples: list[DriveSample] = []

        def plot(sample: DriveSample) -> None:
            if sample.joint not in controlled:
                return
            samples.append(sample)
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
            requested.add_value(sample.time_s, sample.requested_nm, series=sample.joint)
            if sample.effective_target_deg is not None:
                effective.add_value(sample.time_s, sample.effective_target_deg, series=sample.joint)
            clipped.add_value(sample.time_s, sample.clipped_ms, series=sample.joint)

        sim.stepped.connect(plot)
        runtime.load_init(lambda: robot)
        try:
            yield sim
        finally:
            if runtime.folder is not None:
                with (runtime.folder / "drives.csv").open(
                    "x", encoding="utf-8", newline=""
                ) as trace:
                    writer = csv.writer(trace)
                    writer.writerow(f.name for f in fields(DriveSample))
                    writer.writerows(astuple(sample) for sample in samples)
                with (runtime.folder / "mujoco.json").open("x", encoding="utf-8") as out:
                    json.dump(
                        {
                            **sim.summary(),
                            "held_at_zero_deg": held,
                            "biped": biped is not None,
                            "final_body": asdict(robot.body.inertial_state())
                            if robot.body
                            else None,
                        },
                        out,
                        indent=2,
                        allow_nan=False,
                    )
