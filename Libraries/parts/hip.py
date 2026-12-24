"""Three-axis hip. The owning leg lends the same motors to control and observers."""

from dataclasses import dataclass

from microban_control import STS3215

from .commands import move


@dataclass(frozen=True, slots=True)
class Hip:
    yaw: STS3215
    roll: STS3215
    pitch: STS3215

    @property
    def motors(self) -> tuple[STS3215, ...]:
        return self.yaw, self.roll, self.pitch

    def set_pose(self, *, yaw_deg: float, roll_deg: float, pitch_deg: float) -> None:
        move((self.yaw, yaw_deg), (self.roll, roll_deg), (self.pitch, pitch_deg))

    def turn(self, yaw_deg: float) -> None:
        self.yaw.move_to_position(yaw_deg)
