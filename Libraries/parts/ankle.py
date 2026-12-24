"""Two-axis ankle. Absolute pitch and roll share the runtime dispatch cycle."""

from dataclasses import dataclass

from microban_control import STS3215

from .commands import move


@dataclass(frozen=True, slots=True)
class Ankle:
    pitch: STS3215
    roll: STS3215

    @property
    def motors(self) -> tuple[STS3215, ...]:
        return self.pitch, self.roll

    def set_pose(self, *, pitch_deg: float, roll_deg: float) -> None:
        move((self.pitch, pitch_deg), (self.roll, roll_deg))

    def level(self) -> None:
        """Return both relative joint angles to zero."""
        self.set_pose(pitch_deg=0.0, roll_deg=0.0)
