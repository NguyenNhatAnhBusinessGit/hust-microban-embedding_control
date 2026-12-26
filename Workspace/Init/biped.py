"""The 12 joints on virtual servos, for computers without MuJoCo such as the Pi.

Each servo turns at a fixed speed and nothing has weight, so this tests software and
timing only. The IMU and the orientation stay still and upright.
"""

from pathlib import Path

from assemblies import BipedalRigidBody, BipedConfig
from microban_control import IMU, Encoder, ServoBus, SimTransport

from CoreService import RobotContext

DEFAULT_BIPED = (
    Path(__file__).resolve().parents[1] / "Dictionaires" / "default_bipedal_configurations.json"
)


def build_biped(config: BipedConfig | None = None) -> RobotContext:
    config = config or BipedConfig.load(DEFAULT_BIPED)
    sim = SimTransport(tuple(c.servo_id for c in config.servos))
    bus = ServoBus(sim)
    body = BipedalRigidBody(config, bus, clock=sim.now)
    knee = body.right.knee.pitch
    return RobotContext(
        sim,
        bus,
        knee,
        body.left.ankle.roll,
        Encoder("knee-encoder", knee.config.encoder, clock=sim.now),
        IMU("pelvis-imu", clock=sim.now),
        body=body,
    )
