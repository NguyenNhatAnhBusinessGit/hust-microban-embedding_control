"""All device references belong to one robot and its simulation clock."""

from dataclasses import dataclass

from assemblies import BipedalRigidBody
from microban_control import IMU, STS3215, Encoder, ServoBus, SimTransport


@dataclass(frozen=True, slots=True)
class RobotContext:
    sim: SimTransport
    bus: ServoBus
    knee: STS3215
    ankle: STS3215
    encoder: Encoder
    imu: IMU
    extra_motors: tuple[STS3215, ...] = ()
    body: BipedalRigidBody | None = None

    @property
    def motors(self) -> tuple[STS3215, ...]:
        if self.body is not None:
            return self.body.motors
        return self.knee, self.ankle, *self.extra_motors

    def motor(self, name: str) -> STS3215:
        """Resolve a registered motor by its ServoConfig name during setup."""
        for motor in self.motors:
            if motor.name == name:
                return motor
        raise KeyError(name)

    @property
    def devices(self) -> tuple[STS3215 | Encoder | IMU, ...]:
        return *self.motors, self.encoder, self.imu

    def read(self) -> None:
        for motor in self.motors:
            motor.poll()
        knee = self.knee.latest
        if knee is None:
            raise RuntimeError("Missing knee sample")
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
