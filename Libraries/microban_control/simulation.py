"""Deterministic packet tests. No devices, real time sleeps or electrical solver."""

from dataclasses import dataclass

from .profiles import finite, integer, positive
from .protocol import decode, packet, word


@dataclass(slots=True)
class VirtualServo:
    """Change fields to inject observations. Exercise speed is deliberately slow."""

    ticks: int = 2048
    goal: int = 2048
    enabled: bool = False
    status: int = 0
    voltage_v: float = 12.0
    temperature_c: int = 25
    current_a: float = 0.0
    load_fraction: float = 0
    speed_ticks_s: int = 0
    jammed: bool = False
    online: bool = True

    def registers(self) -> bytes:
        buf = bytearray(71)

        def put(a: int, v: int) -> None:
            buf[a : a + 2] = v.to_bytes(2, "little")

        buf[40] = int(self.enabled)
        put(42, self.goal)
        put(56, self.ticks)
        put(58, abs(self.speed_ticks_s) | (32768 if self.speed_ticks_s < 0 else 0))
        put(60, round(abs(self.load_fraction) * 1000) | (1024 if self.load_fraction < 0 else 0))
        buf[62] = round(self.voltage_v * 10)
        buf[63] = self.temperature_c
        buf[65] = self.status
        buf[66] = int(bool(self.speed_ticks_s))
        put(67, self.goal)
        put(69, round(self.current_a / 0.0065))
        return bytes(buf)


class SimTransport:
    """Advance time explicitly, then poll. The register table follows the local chip."""

    def __init__(self, ids: tuple[int, ...] = (1, 2), *, speed_ticks_s: int = 1024) -> None:
        if not ids or len(set(ids)) != len(ids):
            raise ValueError("Provide distinct IDs")
        for i in ids:
            integer(i, 0, 253)
        integer(speed_ticks_s, 1, 32767)
        self.servos = {i: VirtualServo() for i in ids}
        self._speed = speed_ticks_s
        self._time = 0.0
        self._fraction = {i: 0.0 for i in ids}
        self.requests: list[bytes] = []

    def now(self) -> float:
        return self._time

    def advance(self, seconds: float) -> None:
        positive(seconds)
        finite(self._time + seconds)
        self._time += seconds
        for i, s in self.servos.items():
            delta = s.goal - s.ticks
            if not s.enabled or s.jammed or not delta or s.status:
                s.speed_ticks_s = 0
                self._fraction[i] = 0
                continue
            available = self._speed * seconds + self._fraction[i]
            step = min(abs(delta), int(available))
            sign = 1 if delta > 0 else -1
            s.ticks += sign * step
            s.speed_ticks_s = 0 if s.ticks == s.goal else sign * self._speed
            self._fraction[i] = 0 if not s.speed_ticks_s else available - step

    def exchange(self, request: bytes) -> bytes:
        self.requests.append(request)
        frame = decode(request)
        s = self.servos.get(frame.servo_id)
        if s is None or not s.online:
            return b""
        data = frame.data
        result = b""
        if frame.code == 2 and len(data) == 2 and data[1] and sum(data) <= 71:
            result = s.registers()[data[0] : sum(data)]
        elif frame.code == 3 and data == b"\x28\x00":
            s.enabled = False
            s.speed_ticks_s = 0
        elif frame.code == 3 and len(data) == 3 and data[0] == 42 and word(data, 1) < 4096:
            s.goal = word(data, 1)
            s.enabled = True
        elif frame.code != 1 or data:
            return b""
        return packet(frame.servo_id, s.status, result)
