"""All device references belong to one robot and its simulation clock."""

from dataclasses import dataclass

from microban_control import IMU, STS3215, Encoder, ServoBus, SimTransport


@dataclass(frozen=True, slots=True)
class RobotContext:
    sim: SimTransport
    bus: ServoBus
    knee: STS3215
    ankle: STS3215
    encoder: Encoder
    imu: IMU

    @property
    def motors(self) -> tuple[STS3215, STS3215]:
        return self.knee, self.ankle

    @property
    def devices(self) -> tuple[STS3215, STS3215, Encoder, IMU]:
        return self.knee, self.ankle, self.encoder, self.imu

    def read(self) -> None:
        knee = self.knee.poll()
        self.ankle.poll()
        # The offline bench mirrors knee ticks and a stationary body-frame IMU.
        self.encoder.update(knee.position_ticks)
        self.imu.update((0, 0, 9.80665), (0, 0, 0))

    def check_health(self) -> None:
        for device in self.devices:
            if device.closed:
                raise RuntimeError(f"{device.name} closed during simulation")
            device.check_health()
            if device.faults:
                issue = device.faults[0]
                raise RuntimeError(f"{issue.device} reported {issue.code.value}: {issue.detail}")
