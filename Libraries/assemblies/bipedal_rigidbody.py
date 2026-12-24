"""One biped per run. Parts borrow the same servos that RobotRuntime polls and stops.

The physics backend owns integration. Reading state here never advances time,
polls the bus or creates a second controller.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from types import MappingProxyType

from microban_control import STS3215, ServoBus, ServoState, Vec3
from parts import Ankle, Hip, Knee
from parts.commands import move

from .config import BipedConfig

Part = Hip | Knee | Ankle


@dataclass(frozen=True, slots=True)
class Leg:
    hip: Hip
    knee: Knee
    ankle: Ankle

    @property
    def motors(self) -> tuple[STS3215, ...]:
        return *self.hip.motors, *self.knee.motors, *self.ankle.motors

    def set_pose(
        self,
        *,
        hip_yaw_deg: float,
        hip_roll_deg: float,
        hip_pitch_deg: float,
        knee_deg: float,
        ankle_pitch_deg: float,
        ankle_roll_deg: float,
    ) -> None:
        angles = (
            hip_yaw_deg,
            hip_roll_deg,
            hip_pitch_deg,
            knee_deg,
            ankle_pitch_deg,
            ankle_roll_deg,
        )
        move(*zip(self.motors, angles, strict=True))


@dataclass(frozen=True, slots=True)
class BodyInertia:
    """Whole assembly at a given pose. World axes, tensor about the total COM."""

    time_s: float
    mass_kg: float
    com_m: Vec3
    inertia_kg_m2: tuple[Vec3, Vec3, Vec3]


class BipedalRigidBody:
    """Articulated collection of rigid links. Commands use signed joint degrees."""

    def __init__(
        self,
        config: BipedConfig,
        bus: ServoBus,
        *,
        clock: Callable[[], float],
        inertia: Callable[[], BodyInertia] | None = None,
    ) -> None:
        self.config = config
        self._inertia = inertia
        motors: dict[str, STS3215] = {}
        try:
            for cfg in config.servos:
                motors[cfg.profile.name] = STS3215(bus, cfg, clock=clock)
        except BaseException:
            for motor in motors.values():
                motor.close()
            raise
        self.joints: Mapping[str, STS3215] = MappingProxyType(motors)
        self.motors = tuple(motors.values())

        def leg(side: str) -> Leg:
            return Leg(
                Hip(
                    motors[f"{side}_J1_Hip_Yaw"],
                    motors[f"{side}_J2_Hip_Roll"],
                    motors[f"{side}_J3_Hip_Pitch"],
                ),
                Knee(motors[f"{side}_J4_Knee_Pitch"]),
                Ankle(motors[f"{side}_J5_Ankle_Pitch"], motors[f"{side}_J6_Ankle_Roll"]),
            )

        self.right = leg("R")
        self.left = leg("L")
        self.body_parts: Mapping[str, Part] = MappingProxyType(
            {
                "right.hip": self.right.hip,
                "right.knee": self.right.knee,
                "right.ankle": self.right.ankle,
                "left.hip": self.left.hip,
                "left.knee": self.left.knee,
                "left.ankle": self.left.ankle,
            }
        )

    def get_body_parts(self) -> tuple[Part, ...]:
        return tuple(self.body_parts.values())

    def get_body_part(self, name: str) -> Part:
        return self.body_parts[name]

    def set_pose(self, targets_deg: Mapping[str, float]) -> None:
        """Stage any subset of MJCF joint names, after validating the whole request."""
        move(*((self.joints[name], angle) for name, angle in targets_deg.items()))

    def home(self) -> None:
        self.set_pose(dict.fromkeys(self.joints, 0.0))

    def snapshot(self) -> dict[str, ServoState | None]:
        return {name: motor.latest for name, motor in self.joints.items()}

    def inertial_state(self) -> BodyInertia:
        if self._inertia is None:
            raise RuntimeError("Body inertia requires a physics backend")
        return self._inertia()
