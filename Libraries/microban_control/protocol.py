"""Binary framing for the position-mode subset of the Velxio STS3215 chip."""

from dataclasses import dataclass

from .events import FaultCode
from .profiles import integer


class BusError(Exception):
    def __init__(self, code: FaultCode, message: str) -> None:
        self.code = code
        super().__init__(message)


@dataclass(frozen=True, slots=True)
class Frame:
    servo_id: int
    code: int
    data: bytes


def packet(servo_id: int, code: int, data: bytes = b"") -> bytes:
    integer(servo_id, 0, 253)
    integer(code, 0, 255)
    integer(len(data), 0, 253)
    body = bytes((servo_id, len(data) + 2, code)) + data
    return b"\xff\xff" + body + bytes((~sum(body) & 255,))


def decode(raw: bytes, expected_id: int | None = None) -> Frame:
    if not raw:
        raise BusError(FaultCode.TIMEOUT, "No reply")
    if len(raw) < 6 or raw[:2] != b"\xff\xff" or raw[3] + 4 != len(raw) or raw[2] > 253:
        raise BusError(FaultCode.BAD_FRAME, "Invalid frame header or length")
    if sum(raw[2:]) & 255 != 255:
        raise BusError(FaultCode.CHECKSUM, "Bad frame checksum")
    if expected_id is not None and raw[2] != expected_id:
        raise BusError(FaultCode.WRONG_ID, f"Expected ID {expected_id}, got {raw[2]}")
    return Frame(raw[2], raw[4], raw[5:-1])


def word(data: bytes, offset: int) -> int:
    return data[offset] | data[offset + 1] << 8


def signed_magnitude(value: int, sign: int) -> int:
    if value >= sign * 2:
        raise BusError(FaultCode.BAD_FRAME, "Invalid signed magnitude")
    return -(value & (sign - 1)) if value & sign else value
