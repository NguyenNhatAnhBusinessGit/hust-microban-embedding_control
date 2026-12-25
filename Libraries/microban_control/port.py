"""One real serial cable to the servos. Read-only unless a MotionPermit names the servos.

Creating a ServoPort does nothing. open() claims the device, and close() releases it
without sending a servo command. Every message passes the gate in exchange().
The gate is a software check, not an emergency stop. Keep the servo power switch in reach.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from threading import RLock
from time import monotonic
from types import TracebackType
from typing import Protocol, cast

from .device import Clock
from .events import FaultCode
from .profiles import integer, named, positive
from .protocol import BusError, decode, packet, word
from .transport import SerialTransport

COMMON_IDS = (1, *range(11, 17), *range(21, 27))
"""A new servo's usual ID, then the left and right legs of V1."""

_PING, _READ, _WRITE = 1, 2, 3
_ID, _GOAL, _POSITION = 5, 42, 56
_TORQUE_OFF = b"\x28\x00"
_TICKS_PER_TURN = 4096


class GateError(RuntimeError):
    """A message was refused before reaching the cable. This is not a cable fault."""


@dataclass(frozen=True, slots=True)
class MotionPermit:
    """Which servos may move, and how far each command may be from a fresh reading."""

    servo_ids: frozenset[int]
    max_step_deg: float = 5.0
    max_age_s: float = 0.2

    def __post_init__(self) -> None:
        if not isinstance(self.servo_ids, frozenset) or not self.servo_ids:
            raise ValueError("Name the servos that may move, such as frozenset({1})")
        for servo_id in self.servo_ids:
            integer(servo_id, 0, 253)
        positive(self.max_step_deg, self.max_age_s)

    @property
    def max_step_ticks(self) -> int:
        """The nearest encoder tick, so that a 5 degree step is allowed by 5 degrees."""
        return round(self.max_step_deg * _TICKS_PER_TURN / 360)


class PortStream(Protocol):
    """The part of a pySerial port used here."""

    def read(self, size: int, /) -> bytes: ...
    def write(self, data: bytes, /) -> int: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


def open_serial(device: str, baudrate: int, timeout_s: float) -> PortStream:
    """Open the device for this program only. Needs the optional serial package."""
    try:
        import serial
    except ImportError as exc:
        raise ImportError(
            'Real servos need pySerial. Run: python -m pip install -e ".[serial]"'
        ) from exc
    return cast(
        PortStream,
        serial.Serial(
            device, baudrate, timeout=timeout_s, write_timeout=max(timeout_s, 0.1), exclusive=True
        ),
    )


class ServoPort:
    """A Transport for ServoBus. It owns the cable and knows no joints."""

    def __init__(
        self,
        device: str,
        *,
        baudrate: int = 1_000_000,
        timeout_s: float = 0.02,
        motion: MotionPermit | None = None,
        clock: Clock = monotonic,
    ) -> None:
        named(device)
        integer(baudrate, 1, 10_000_000)
        positive(timeout_s)
        if motion is not None and not isinstance(motion, MotionPermit):
            raise TypeError("Expected a MotionPermit")
        self.device = device
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self.motion = motion
        self._clock = clock
        self._lock = RLock()
        self._stream: PortStream | None = None
        self._positions: dict[int, tuple[int, float]] = {}

    @property
    def read_only(self) -> bool:
        return self.motion is None

    @property
    def is_open(self) -> bool:
        return self._stream is not None

    def open(self) -> None:
        with self._lock:
            if self._stream is not None:
                raise RuntimeError(f"{self.device} is already open")
            self._stream = open_serial(self.device, self.baudrate, self.timeout_s)

    def close(self) -> None:
        """Release the device. This never sends a servo command."""
        with self._lock:
            stream, self._stream = self._stream, None
            self._positions.clear()
            if stream is not None:
                stream.close()

    def __enter__(self) -> ServoPort:
        self.open()
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self.close()

    def _drop(self) -> None:
        """Give up on a broken cable. Keep the original error if closing fails too."""
        try:
            self.close()
        except Exception:  # The device is already gone.
            pass

    def _check(self, request: bytes) -> tuple[int, int, bytes]:
        """Allow only the listed messages. Anything else is refused."""
        try:
            frame = decode(request)
        except BusError as exc:
            raise GateError(f"Refused a malformed or broadcast message: {exc}") from exc
        sid, code, data = frame.servo_id, frame.code, frame.data
        if (
            (code == _PING and not data)
            or (code == _READ and len(data) == 2)
            or (code == _WRITE and data == _TORQUE_OFF)
        ):
            return sid, code, data
        if code == _WRITE and len(data) == 3 and data[0] == _GOAL:
            self._check_move(sid, word(data, 1))
            return sid, code, data
        raise GateError(f"Refused instruction {code} for servo {sid}. It is not on the list")

    def _check_move(self, sid: int, goal: int) -> None:
        permit = self.motion
        if permit is None:
            raise GateError(f"Refused to move servo {sid}. The port is read-only")
        if sid not in permit.servo_ids:
            raise GateError(f"Refused to move servo {sid}. The permit does not name it")
        if sid not in self._positions:
            raise GateError(f"Refused to move servo {sid}. Read its position first")
        ticks, seen = self._positions[sid]
        age = self._clock() - seen
        if not 0 <= age <= permit.max_age_s:
            raise GateError(f"Refused to move servo {sid}. Its last reading is {age:.3f} s old")
        if goal >= _TICKS_PER_TURN or abs(goal - ticks) > permit.max_step_ticks:
            step = (goal - ticks) * 360 / _TICKS_PER_TURN
            raise GateError(
                f"Refused to move servo {sid} by {step:.1f} deg. "
                f"The limit is {permit.max_step_deg:g} deg per command"
            )

    def exchange(self, request: bytes) -> bytes:
        """Check one message, send it once and return the reply. Never retries."""
        with self._lock:
            sid, code, data = self._check(request)
            stream = self._stream
            if stream is None:
                raise OSError(f"{self.device} is not open")
            try:
                # An unplugged device can raise termios.error here, which is not an OSError.
                stream.reset_input_buffer()
            except Exception as exc:
                self._drop()
                raise OSError(f"Lost {self.device}: {exc}") from exc
            sent = self._clock()
            try:
                answer = SerialTransport(stream).exchange(request)
            except OSError:
                self._drop()
                raise
            if answer == request and code != _PING:
                raise BusError(
                    FaultCode.BAD_FRAME, "The adapter repeated our own message instead of a reply"
                )
            if code == _READ:
                self._remember(sid, data, answer, sent)
            return answer

    def _remember(self, sid: int, data: bytes, answer: bytes, sent: float) -> None:
        """Keep the last position for the step check, dated from before the request."""
        start, length = data
        if not start <= _POSITION <= start + length - 2:
            return
        self._positions.pop(sid, None)
        reply = decode(answer, sid)
        if len(reply.data) == length:
            ticks = word(reply.data, _POSITION - start)
            if ticks < _TICKS_PER_TURN:
                self._positions[sid] = ticks, sent

    def scan(self, ids: Iterable[int] = COMMON_IDS) -> tuple[int, ...]:
        """Return the IDs that answer. Two servos with the same ID can look like one.

        This reads the ID register. An echoed ping would look like a servo that is not there.
        """
        found = []
        for servo_id in ids:
            try:
                reply = decode(self.exchange(packet(servo_id, _READ, bytes((_ID, 1)))), servo_id)
            except BusError as exc:
                if exc.code == FaultCode.TIMEOUT:
                    continue
                raise BusError(
                    exc.code,
                    f"Unclear answer for ID {servo_id}: {exc}. "
                    "Two servos may share this ID, so connect one at a time",
                ) from exc
            if reply.data != bytes((servo_id,)):
                raise BusError(FaultCode.BAD_FRAME, f"Servo {servo_id} did not confirm its ID")
            found.append(servo_id)
        return tuple(found)
