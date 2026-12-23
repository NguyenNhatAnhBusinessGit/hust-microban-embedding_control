"""Edit joint IDs, mounting and profiles here. No ports are opened."""

from collections.abc import Callable

from microban_control import (
    IMU,
    STS3215,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    ActuatorProfile,
    Encoder,
    ServoBus,
    ServoConfig,
    SimTransport,
)

from CoreService import RobotContext

# Add one entry per extra virtual motor, for example ServoConfig(3, name="hip").
EXTRA_SERVOS: tuple[ServoConfig, ...] = ()


def build(
    extra: tuple[ServoConfig, ...] = EXTRA_SERVOS,
    *,
    transport_factory: Callable[[tuple[int, ...]], SimTransport] = SimTransport,
    knee_profile: ActuatorProfile = V1_RIGHT_KNEE,
) -> RobotContext:
    knee_config = ServoConfig(1, name="knee", profile=knee_profile)
    ankle_config = ServoConfig(2, name="ankle", direction=-1, profile=V1_LEFT_ANKLE)
    configs = (knee_config, ankle_config, *extra)
    sim = transport_factory(tuple(config.servo_id for config in configs))
    bus = ServoBus(sim)
    knee, ankle, *others = (STS3215(bus, config, clock=sim.now) for config in configs)
    encoder = Encoder("knee-encoder", knee.config.encoder, clock=sim.now)
    imu = IMU("pelvis-imu", clock=sim.now)
    return RobotContext(sim, bus, knee, ankle, encoder, imu, tuple(others))
