"""One-axis knee. Use pitch.sampled and pitch.limit_hit to observe the servo."""

from dataclasses import dataclass

from microban_control import STS3215


@dataclass(frozen=True, slots=True)
class Knee:
    pitch: STS3215

    @property
    def motors(self) -> tuple[STS3215, ...]:
        return (self.pitch,)

    def flex(self, angle_deg: float) -> None:
        """Set absolute knee flexion in degrees from straight."""
        self.pitch.move_to_position(angle_deg)

    def extend(self) -> None:
        self.flex(0.0)
