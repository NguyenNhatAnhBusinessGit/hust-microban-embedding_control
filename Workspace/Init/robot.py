"""Edit joint IDs, mounting and profiles here. No ports are opened."""

from microban_control import (
    IMU,
    STS3215,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    Encoder,
    ServoBus,
    ServoConfig,
    SimTransport,
)

from CoreService import RobotContext


def build() -> RobotContext:
    sim = SimTransport()
    bus = ServoBus(sim)
    knee = STS3215(bus, ServoConfig(1, name="knee", profile=V1_RIGHT_KNEE), clock=sim.now)
    ankle = STS3215(
        bus, ServoConfig(2, name="ankle", direction=-1, profile=V1_LEFT_ANKLE), clock=sim.now
    )
    encoder = Encoder("knee-encoder", knee.config.encoder, clock=sim.now)
    imu = IMU("pelvis-imu", clock=sim.now)
    return RobotContext(sim, bus, knee, ankle, encoder, imu)
