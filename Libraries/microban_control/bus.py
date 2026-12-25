"""One shared transport with exactly one request in flight."""

from threading import Lock

from .events import FaultCode
from .profiles import integer
from .protocol import BusError, Frame, decode, packet
from .simulation import SimTransport
from .transport import Transport


class ServoBus:
    def __init__(self, transport: Transport) -> None:
        self._transport = transport
        self._lock = Lock()
        self._ids: set[int] = set()

    @property
    def transport(self) -> Transport:
        return self._transport

    @property
    def simulated(self) -> bool:
        """True for virtual servos. False means unknown, since a stream cannot tell."""
        return isinstance(self._transport, SimTransport)

    def claim(self, servo_id: int) -> None:
        integer(servo_id, 0, 253)
        with self._lock:
            if servo_id in self._ids:
                raise ValueError(f"Servo ID {servo_id} is already in use on this bus")
            self._ids.add(servo_id)

    def release(self, servo_id: int) -> None:
        with self._lock:
            self._ids.discard(servo_id)

    def _request(self, servo_id: int, instruction: int, payload: bytes, expected: int) -> Frame:
        raw = packet(servo_id, instruction, payload)
        try:
            with self._lock:
                answer = self._transport.exchange(raw)
        except TimeoutError as exc:
            raise BusError(FaultCode.TIMEOUT, str(exc)) from exc
        except OSError as exc:
            raise BusError(FaultCode.DISCONNECTED, str(exc)) from exc
        frame = decode(answer, servo_id)
        if len(frame.data) != expected:
            raise BusError(FaultCode.BAD_FRAME, f"Expected {expected} parameters")
        return frame

    def ping(self, servo_id: int) -> Frame:
        return self._request(servo_id, 1, b"", 0)

    def read(self, servo_id: int, register: int, length: int) -> Frame:
        integer(register, 0, 70)
        integer(length, 1, 71 - register)
        return self._request(servo_id, 2, bytes((register, length)), length)

    def goal(self, servo_id: int, ticks: int) -> Frame:
        integer(ticks, 0, 4095)
        return self._request(servo_id, 3, b"\x2a" + ticks.to_bytes(2, "little"), 0)

    def torque_off(self, servo_id: int) -> Frame:
        return self._request(servo_id, 3, b"\x28\x00", 0)
