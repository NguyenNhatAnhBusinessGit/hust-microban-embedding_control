"""Connect the same servo definitions to the simulator or to a real cable.

The address decides. Without a Hardware value every servo is simulated. A servo's ID stays
in its ServoConfig and is never repeated in the address. Nothing opens at import time.
"""

from __future__ import annotations

import logging
import time
from collections.abc import Generator, Iterable
from contextlib import contextmanager
from dataclasses import dataclass

from .bus import ServoBus
from .config import ServoConfig
from .device import Clock
from .port import MotionPermit, ServoPort
from .profiles import integer, named, positive, require_instance
from .servo import STS3215
from .simulation import SimTransport
from .transport import Transport

_log = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class ServoLink:
    """Where the servos are. Without a permit they can be read but not moved."""

    device: str
    baudrate: int = 1_000_000
    motion: MotionPermit | None = None

    def __post_init__(self) -> None:
        named(self.device)
        integer(self.baudrate, 1, 10_000_000)
        if self.motion is not None:
            require_instance(self.motion, MotionPermit)


@dataclass(frozen=True, slots=True)
class Hardware:
    """Addresses of the real parts of one robot."""

    servos: ServoLink

    def __post_init__(self) -> None:
        require_instance(self.servos, ServoLink)


@dataclass(frozen=True, slots=True)
class ServoRig:
    """Named servos on one bus. Valid only inside connect()."""

    bus: ServoBus
    motors: tuple[STS3215, ...]
    now: Clock

    @property
    def simulated(self) -> bool:
        return self.bus.simulated

    def __getitem__(self, name: str) -> STS3215:
        for motor in self.motors:
            if motor.name == name:
                return motor
        raise KeyError(name)

    def wait(self, seconds: float) -> None:
        """Advance simulated time, or really wait when the servos are real."""
        positive(seconds)
        transport = self.bus.transport
        if isinstance(transport, SimTransport):
            transport.advance(seconds)
        else:
            time.sleep(seconds)


@contextmanager
def connect(
    configs: Iterable[ServoConfig], hardware: Hardware | None = None
) -> Generator[ServoRig, None, None]:
    """Yield the servos, then release them. Entering never moves or polls a servo.

    On exit, each real servo named in the motion permit gets one torque-off attempt.
    A joint holding a load can drop, so support it first.
    """
    servos = tuple(configs)
    for config in servos:
        require_instance(config, ServoConfig)
    ids = tuple(config.servo_id for config in servos)
    names = [config.name or f"sts-{config.servo_id}" for config in servos]
    if not servos or len(set(ids)) != len(ids) or len(set(names)) != len(names):
        raise ValueError("Give at least one servo, each with its own ID and name")
    if hardware is None:
        sim = SimTransport(ids)
        with _rig(sim, servos, sim.now, frozenset()) as rig:
            yield rig
        return
    require_instance(hardware, Hardware)
    link = hardware.servos
    movable = link.motion.servo_ids if link.motion is not None else frozenset[int]()
    if not movable <= set(ids):
        raise ValueError(f"The permit names unknown servos: {sorted(movable - set(ids))}")
    start = time.monotonic()
    with ServoPort(link.device, baudrate=link.baudrate, motion=link.motion) as port:
        with _rig(port, servos, lambda: time.monotonic() - start, movable) as rig:
            yield rig


@contextmanager
def _rig(
    transport: Transport, servos: tuple[ServoConfig, ...], now: Clock, stop_ids: frozenset[int]
) -> Generator[ServoRig, None, None]:
    bus = ServoBus(transport)
    motors = tuple(STS3215(bus, config, clock=now) for config in servos)
    failed: list[Exception] = []
    try:
        yield ServoRig(bus, motors, now)
    finally:
        # A move can take effect even if its reply was lost, so stop every permitted servo.
        for motor in motors:
            if motor.servo_id in stop_ids and not motor.closed:
                try:
                    motor.stop()
                except Exception as exc:
                    failed.append(exc)
                    _log.exception("Stop failed for %s. Switch off its power", motor.name)
        for motor in motors:
            motor.close()
    if failed:
        raise RuntimeError("One or more servos did not confirm the stop") from failed[0]
