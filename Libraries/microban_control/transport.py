"""Explicit I/O boundary. Nothing here discovers or opens a serial port."""

from __future__ import annotations

from typing import Protocol

from .events import FaultCode
from .protocol import BusError


class Transport(Protocol):
    def exchange(self, request: bytes) -> bytes: ...


class SerialStream(Protocol):
    """Caller-owned serial stream with finite read/write timeouts."""

    def read(self, size: int, /) -> bytes: ...
    def write(self, data: bytes, /) -> int: ...


class SerialTransport:
    """Use an already-open pySerial stream in the simulated Pi Linux guest."""

    def __init__(self, stream: SerialStream) -> None:
        self.stream = stream

    def _read(self, size: int) -> bytes:
        buf = bytearray()
        while len(buf) < size:
            chunk = self.stream.read(size - len(buf))
            if not chunk:
                raise BusError(FaultCode.TIMEOUT, f"Received {len(buf)} of {size} bytes")
            buf.extend(chunk)
        return bytes(buf)

    def exchange(self, request: bytes) -> bytes:
        if self.stream.write(request) != len(request):
            raise BusError(FaultCode.DISCONNECTED, "Incomplete serial write")
        header = self._read(4)
        if header[:2] != b"\xff\xff" or header[3] < 2:
            raise BusError(FaultCode.BAD_FRAME, "Invalid response header")
        return header + self._read(header[3])
