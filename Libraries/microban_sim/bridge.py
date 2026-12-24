"""Connect acknowledged STS3215 commands to MuJoCo and publish encoder feedback.

The workspace owns this virtual transport and closes it before releasing physics.
The runtime is the only clock. Signal handlers never integrate or poll a motor.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from microban_control import STS3215, Motion, Record, SimTransport

from .mujoco import MuJoCoSimulation


@dataclass(slots=True)
class _Binding:
    servo: STS3215
    joint: str
    acknowledged: Motion | None = None
    acknowledged_ticks: int | None = None


class MuJoCoTransport(SimTransport):
    """Preserve virtual STS packets. Replace only the simulated motion and clock."""

    def __init__(self, simulation: MuJoCoSimulation, ids: tuple[int, ...]) -> None:
        super().__init__(ids)
        self.simulation = simulation
        self._bindings: dict[int, _Binding] = {}
        self._disconnect: list[Callable[[], None]] = []

    def now(self) -> float:
        return self.simulation.now()

    def sync_servo(self, servo: STS3215, joint: str | None = None) -> None:
        """Bind once before the first read. The profile name defaults to the V1 joint."""
        joint = servo.profile.name if joint is None else joint
        sid = servo.servo_id
        if sid not in self.servos or sid in self._bindings or servo.closed:
            raise ValueError(f"Invalid or duplicate simulated servo ID {sid}")
        if any(b.joint == joint for b in self._bindings.values()):
            raise ValueError(f"Joint already bound: {joint}")
        if servo.latest is not None:
            raise ValueError("Bind before the first servo read")
        self.simulation.register_joint(joint, servo.calibration)
        lo, hi = self.simulation.joint_limits_deg(joint)
        if servo.limits.min_deg < lo - 1e-9 or servo.limits.max_deg > hi + 1e-9:
            raise ValueError(f"Servo limits exceed model limits for {joint}")
        binding = _Binding(servo, joint)
        self._reflect(binding)

        def commanded(command: Motion) -> None:
            binding.acknowledged = command
            binding.acknowledged_ticks = self.servos[sid].goal

        def stopped(event: Record) -> None:
            binding.acknowledged = None
            binding.acknowledged_ticks = None
            self.simulation.stop(joint)

        self._bindings[sid] = binding
        self._disconnect.extend(
            [
                servo.commanded.connect(commanded).disconnect,
                servo.stopped.connect(stopped).disconnect,
            ]
        )

    def _reflect(self, binding: _Binding) -> None:
        encoder = binding.servo.config.encoder
        register = self.servos[binding.servo.servo_id]
        register.ticks = encoder.ticks(self.simulation.position_deg(binding.joint))
        speed = self.simulation.speed_deg_s(binding.joint)
        ticks = round(encoder.direction * speed * encoder.ticks_per_turn / 360)
        if abs(ticks) > 32767:
            raise ValueError(f"Simulated speed exceeds encoder range for {binding.joint}")
        register.speed_ticks_s = ticks

    def advance(self, seconds: float) -> None:
        if self._bindings.keys() != self.servos.keys():
            raise RuntimeError("Bind every simulated servo before advancing MuJoCo")
        for sid, binding in self._bindings.items():
            servo, register = binding.servo, self.servos[sid]
            # Listener failures are isolated by Signal. Refuse a missing acknowledgement
            # here in the required runtime phase rather than applying an old target.
            if (
                servo.closed
                or binding.acknowledged is not servo.last_command
                or register.enabled != (binding.acknowledged is not None)
                or (register.enabled and register.goal != binding.acknowledged_ticks)
            ):
                raise RuntimeError(f"Command and register disagree for {servo.name}")
            if register.enabled and not register.status:
                # The virtual bus has already applied mounting sign, zero and rounding.
                degrees = servo.config.encoder.angle(register.goal)
                self.simulation.set_target_deg(binding.joint, degrees)
            else:
                self.simulation.stop(binding.joint)
        self.simulation.step(seconds)
        for binding in self._bindings.values():
            self._reflect(binding)

    def close(self) -> None:
        for disconnect in self._disconnect:
            disconnect()
        self._disconnect.clear()
        for binding in self._bindings.values():
            self.simulation.stop(binding.joint)
        self._bindings.clear()
