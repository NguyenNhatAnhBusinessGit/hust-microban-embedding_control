"""STS3215 in position mode using the Velxio practice chip's register contract."""

from math import ceil, floor
from time import monotonic

from .actuator import Actuator
from .bus import ServoBus
from .config import ServoConfig
from .device import Clock
from .events import FaultCode, ServoState
from .profiles import C018
from .protocol import BusError, signed_magnitude, word


class STS3215(Actuator[ServoState]):
    def __init__(self, bus: ServoBus, config: ServoConfig, *, clock: Clock = monotonic) -> None:
        if config.profile.model not in (None, C018):
            raise ValueError("Expected a C018 profile")
        super().__init__(config.name or f"sts-{config.servo_id}", config.profile, clock=clock)
        self._bus = bus
        self._config = config
        enc = config.encoder
        ends = sorted(
            enc.zero_ticks + angle * enc.direction * 4096 / 360
            for angle in (self.limits.min_deg, self.limits.max_deg)
        )
        self._lo, self._hi = ceil(ends[0]), floor(ends[1])
        if self._hi < self._lo:
            raise ValueError("No encoder tick inside these limits")
        bus.claim(config.servo_id)

    @property
    def config(self) -> ServoConfig:
        return self._config

    @property
    def servo_id(self) -> int:
        return self.config.servo_id

    @property
    def simulated(self) -> bool:
        return self._bus.simulated

    def ping(self) -> bool:
        """A valid status reply proves connectivity. A fault may still be active."""
        result = self._io(lambda: self._bus.ping(self.servo_id))
        if result.code:
            self._status(result.code)
        return True

    def _status(self, status: int) -> None:
        self._condition(
            FaultCode.OVERLOAD, bool(status & 32), f"STS overload bit, status 0x{status:02x}"
        )
        self._condition(
            FaultCode.DEVICE_STATUS, bool(status & ~32), f"Other STS status bits 0x{status:02x}"
        )

    def _read(self) -> ServoState:
        frame = self._bus.read(self.servo_id, 56, 15)
        data = frame.data
        ticks = word(data, 0)
        speed = signed_magnitude(word(data, 2), 32768)
        load = signed_magnitude(word(data, 4), 1024)
        if ticks > 4095 or abs(load) > 1000 or data[10] > 1:
            raise BusError(FaultCode.BAD_FRAME, "Invalid position, load or motion flag")
        return ServoState(
            device=self.name,
            time_s=self._now(),
            position_deg=self.config.encoder.angle(ticks),
            target_deg=self.target_deg,
            position_ticks=ticks,
            speed_deg_s=self.config.direction * speed * 360 / 4096,
            voltage_v=data[6] / 10,
            current_a=word(data, 13) * 0.0065,
            temperature_c=data[7],
            load_fraction=load / 1000,
            status=frame.code | data[9],
            moving=bool(data[10]),
        )

    def _inspect(self, state: ServoState) -> None:
        super()._inspect(state)
        self._status(state.status)
        p = self.monitor
        for code, value, limit in (
            (FaultCode.HIGH_CURRENT, state.current_a, p.max_current_a),
            (FaultCode.HIGH_TEMPERATURE, state.temperature_c, p.max_temperature_c),
            (FaultCode.HIGH_VOLTAGE, state.voltage_v, p.max_voltage_v),
            (FaultCode.LOW_VOLTAGE, state.voltage_v, p.min_voltage_v),
            (FaultCode.HIGH_LOAD, abs(state.load_fraction), p.max_load_fraction),
        ):
            if limit is not None:
                active = value < limit if code == FaultCode.LOW_VOLTAGE else value > limit
                self._condition(
                    code, active, f"{code.value} observed {value:g}, threshold {limit:g}"
                )

    def _move(self, angle_deg: float) -> None:
        # Round inward at the two boundary ticks. Never wrap across a turn.
        ticks = min(self._hi, max(self._lo, self.config.encoder.ticks(angle_deg)))
        status = self._bus.goal(self.servo_id, ticks).code
        if status:
            self._status(status)
            raise BusError(
                FaultCode.OVERLOAD if status & 32 else FaultCode.DEVICE_STATUS,
                "Nonzero status on write. Re-read before relying on the target.",
            )

    def _stop(self) -> None:
        status = self._bus.torque_off(self.servo_id).code
        if status:
            self._status(status)

    def close(self) -> None:
        if not self.closed:
            self._bus.release(self.servo_id)
        super().close()
