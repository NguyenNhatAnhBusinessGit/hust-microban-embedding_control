"""Drive one biped with one policy. The runtime calls update() in its control phase.

The controller is the only joint writer while mounted. It reads cached samples,
never polls a device and never sends a target outside a joint's limits.
"""

from __future__ import annotations

import logging
import math
from collections.abc import Callable
from typing import Protocol

from assemblies import BipedalRigidBody
from microban_control import IMU, Graphs, Vec3

from .bundle import PolicyError
from .policy import Policy, PolicyInput

_log = logging.getLogger(__name__)

START_SPEED_DEG_S = 30.0
SETTLE_S = 0.5
ROUNDING_DEG = 0.01  # Smaller than any encoder step. float32 noise at a limit is not a reach.
GAIN_MISMATCH = 0.1  # Warn when training and this robot differ by more than 10%.

Orientation = tuple[float, float, float, float]


class Robot(Protocol):
    """The parts of RobotContext a policy needs."""

    @property
    def body(self) -> BipedalRigidBody | None: ...
    @property
    def imu(self) -> IMU: ...
    @property
    def read_orientation(self) -> Callable[[], Orientation]: ...


class PolicyController:
    """Move to the start pose, then hand the joints to the policy."""

    def __init__(self, policy: Policy, robot: Robot, *, frequency: int, graphs: Graphs) -> None:
        body, spec = robot.body, policy.spec
        if body is None:
            raise PolicyError("A policy needs the 12-joint robot. Add --biped")
        if set(spec.joints) != set(body.joints):
            raise PolicyError(
                f"Policy {spec.name} drives other joints. "
                f"Missing {sorted(set(body.joints) - set(spec.joints))}, "
                f"unknown {sorted(set(spec.joints) - set(body.joints))}"
            )
        for port in spec.inputs:
            if port.role in ("joint_pos", "joint_vel") and set(port.labels) - set(body.joints):
                raise PolicyError(f"Input {port.name} asks for joints this robot does not have")
        if spec.rate_hz > frequency or frequency % spec.rate_hz:
            raise PolicyError(
                f"A {spec.rate_hz} Hz policy would run unevenly on the {frequency} Hz clock"
            )
        self.policy = policy
        self.command: Vec3 = (0.0, 0.0, 0.0)
        self.running = False
        self.steps = 0
        self.held: dict[str, int] = dict.fromkeys(body.joints, 0)
        self.worst_deg: dict[str, float] = dict.fromkeys(body.joints, 0.0)
        self._robot = robot
        self._body = body
        self._elapsed = 0.0
        self._from: dict[str, float] = {}
        pose = policy.start_pose
        if pose is None:
            _log.warning(
                "Policy %s has no start_pose.json. Starting with every joint at zero", spec.name
            )
            pose = dict.fromkeys(body.joints, 0.0)
        self._start = {name: math.degrees(angle) for name, angle in pose.items()}
        for name, angle in self._start.items():
            if not body.joints[name].limits.contains(angle):
                raise PolicyError(f"The start pose puts {name} at {angle:.1f} deg, past its limit")
        self._check_gains()
        self._past = graphs.create_graph("Policy target past the limit", unit="°")

    def _check_gains(self) -> None:
        """The servos cannot take these gains, so only report a mismatch."""
        off = []
        for name, (kp, kd) in self.policy.gains.items():
            here = self._body.joints[name].calibration
            if here is None:
                continue
            pairs = ((kp, here.kp_nm_rad), (kd, here.kd_nm_s_rad))
            if any(
                trained is not None and not math.isclose(trained, used, rel_tol=GAIN_MISMATCH)
                for trained, used in pairs
            ):
                off.append(name)
        if off:
            _log.warning(
                "Policy %s was trained with different motor stiffness or damping for %s",
                self.policy.spec.name,
                ", ".join(off),
            )

    def _observe(self) -> PolicyInput:
        position: dict[str, float] = {}
        speed: dict[str, float] = {}
        for name, motor in self._body.joints.items():
            sample = motor.latest
            if sample is None:
                raise RuntimeError(f"No reading from {name} yet")
            position[name] = math.radians(sample.position_deg)
            speed[name] = math.radians(sample.speed_deg_s)
        imu = self._robot.imu.latest
        if imu is None:
            raise RuntimeError("No IMU reading yet")
        return PolicyInput(
            position, speed, self._robot.read_orientation(), imu.gyro_rad_s, self.command
        )

    def _approach(self, dt_s: float) -> bool:
        """Move every joint to the start pose together. Return False once settled."""
        if not self._from:
            self._from = {
                name: math.degrees(angle) for name, angle in self._observe().joint_pos.items()
            }
        self._elapsed += dt_s
        far = max(abs(self._start[name] - angle) for name, angle in self._from.items())
        travel = far / START_SPEED_DEG_S
        if self._elapsed > travel + SETTLE_S:
            return False
        part = min(1.0, self._elapsed / travel) if travel else 1.0
        self._send({n: a + part * (self._start[n] - a) for n, a in self._from.items()})
        return True

    def _send(self, targets_deg: dict[str, float]) -> None:
        for name, angle in targets_deg.items():
            self._body.joints[name].track_position(angle)

    def update(self, dt_s: float) -> None:
        if not self.running:
            if self._approach(dt_s):
                return
            self.policy.reset()
            self.running = True
        now = self._observe()
        targets: dict[str, float] = {}
        for name, angle in self.policy.step(now).items():
            motor = self._body.joints[name]
            wanted = math.degrees(angle)
            targets[name] = min(motor.limits.max_deg, max(motor.limits.min_deg, wanted))
            past = abs(wanted - targets[name])
            sample = motor.latest
            if sample is not None:
                self._past.add_value(sample.time_s, past, series=name)
            if past > ROUNDING_DEG:
                if not self.held[name]:
                    _log.warning(
                        "Policy asked %s for %.1f deg. Held at its limit of %.1f deg",
                        name,
                        wanted,
                        targets[name],
                    )
                self.held[name] += 1
                self.worst_deg[name] = max(self.worst_deg[name], past)
        self.steps += 1
        self._send(targets)

    def summary(self) -> dict[str, object]:
        """Evidence for runtime.json."""
        spec = self.policy.spec
        return {
            "name": spec.name,
            "sha256": spec.sha256,
            "rate_hz": spec.rate_hz,
            "steps": self.steps,
            "held_at_limit": {
                name: {"steps": count, "worst_deg": self.worst_deg[name]}
                for name, count in self.held.items()
                if count
            },
            "trained_gains": {
                name: {"kp_nm_rad": kp, "kd_nm_s_rad": kd}
                for name, (kp, kd) in self.policy.gains.items()
            },
        }
