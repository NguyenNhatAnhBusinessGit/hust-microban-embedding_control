"""Typed sample ingress for a recorded stream, simulation or injected reader."""

from time import monotonic

from .device import Clock, Device
from .events import EncoderState, FaultCode, IMUState
from .profiles import EncoderProfile, IMUProfile, MonitorProfile, Vec3, vector

_MONITOR = MonitorProfile()
_ENCODER = EncoderProfile()
_IMU = IMUProfile()


class Encoder(Device[EncoderState]):
    """Single-turn absolute position. This intentionally does not unwrap rotations."""

    def __init__(
        self,
        name: str,
        profile: EncoderProfile = _ENCODER,
        *,
        monitor: MonitorProfile = _MONITOR,
        clock: Clock = monotonic,
    ) -> None:
        super().__init__(name, monitor, clock)
        self.profile = profile

    def update(self, ticks: int) -> EncoderState:
        self._ensure_open()
        try:
            angle = self.profile.angle(ticks)
        except ValueError as exc:
            self._condition(FaultCode.OUT_OF_RANGE, True, str(exc))
            raise
        self._condition(FaultCode.OUT_OF_RANGE, False, "Encoder in range")
        return self._publish(EncoderState(self.name, self._now(), ticks, angle))


def _subtract(v: Vec3, bias: Vec3) -> Vec3:
    return (v[0] - bias[0], v[1] - bias[1], v[2] - bias[2])


class IMU(Device[IMUState]):
    """Input axes must already be in the configured frame. No attitude estimator."""

    def __init__(
        self,
        name: str,
        profile: IMUProfile = _IMU,
        *,
        monitor: MonitorProfile = _MONITOR,
        clock: Clock = monotonic,
    ) -> None:
        super().__init__(name, monitor, clock)
        self.profile = profile

    def update(self, accel_m_s2: Vec3, gyro_rad_s: Vec3) -> IMUState:
        self._ensure_open()
        p = self.profile
        try:
            vector(accel_m_s2)
            vector(gyro_rad_s)
            accel = _subtract(accel_m_s2, p.accel_bias_m_s2)
            gyro = _subtract(gyro_rad_s, p.gyro_bias_rad_s)
            vector(accel)
            vector(gyro)
        except ValueError as exc:
            self._condition(FaultCode.INVALID_SAMPLE, True, str(exc))
            raise
        self._condition(FaultCode.INVALID_SAMPLE, False, "Finite 3-axis data")
        exceeded = (
            max(map(abs, accel_m_s2)) > p.max_accel_m_s2
            or max(map(abs, gyro_rad_s)) > p.max_gyro_rad_s
        )
        self._condition(
            FaultCode.OUT_OF_RANGE,
            exceeded,
            "IMU per-axis range exceeded" if exceeded else "IMU in range",
        )
        if exceeded:
            raise ValueError("IMU per-axis range exceeded")
        return self._publish(IMUState(self.name, self._now(), p.frame, accel, gyro))
