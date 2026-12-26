"""Typed event values. Times are monotonic seconds in the device clock domain."""

from dataclasses import dataclass
from enum import Enum
from typing import Literal, get_args

from .profiles import Vec3

# Where a run's readings came from, in the vocabulary of the team's trial format.
# "bench" is real hardware. "synthetic" is made-up data, such as a known test case.
Source = Literal["simulation", "synthetic", "bench"]
SOURCES: tuple[Source, ...] = get_args(Source)


def check_source(value: object) -> Source:
    for source in SOURCES:
        if value == source:
            return source
    raise ValueError(f"Unknown data source {value!r}. Use one of {', '.join(SOURCES)}")


class FaultCode(str, Enum):
    TIMEOUT = "timeout"
    DISCONNECTED = "disconnected"
    BAD_FRAME = "bad_frame"
    WRONG_ID = "wrong_id"
    CHECKSUM = "checksum"
    STALE = "stale"
    INVALID_SAMPLE = "invalid_sample"
    OUT_OF_RANGE = "out_of_range"
    LOW_VOLTAGE = "low_voltage"
    HIGH_VOLTAGE = "high_voltage"
    HIGH_CURRENT = "high_current"
    HIGH_TEMPERATURE = "high_temperature"
    HIGH_LOAD = "high_load"
    OVERLOAD = "overload"
    DEVICE_STATUS = "device_status"
    TARGET_TIMEOUT = "target_timeout"


class Kind(str, Enum):
    SAMPLE = "sample"
    FAULT = "fault"
    RECOVERED = "recovered"
    COMMANDED = "commanded"
    LIMIT = "limit"
    REJECTED = "rejected"
    REACHED = "reached"
    STOPPED = "stopped"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class Record:
    device: str
    time_s: float


@dataclass(frozen=True, slots=True)
class Fault(Record):
    code: FaultCode
    detail: str


@dataclass(frozen=True, slots=True)
class Motion(Record):
    target_deg: float


@dataclass(frozen=True, slots=True)
class Setpoint(Motion):
    """One point of a stream. The joint may lag it or never arrive, so it has no deadline."""


@dataclass(frozen=True, slots=True)
class ControlCommand(Motion):
    """A confirmed outer-loop write, with the observation that produced it."""

    goal_deg: float
    measured_deg: float
    sample_time_s: float
    dt_s: float
    controller: str


@dataclass(frozen=True, slots=True)
class Rejection(Record):
    target_deg: float | None
    reason: str


@dataclass(frozen=True, slots=True)
class ActuatorState(Record):
    position_deg: float
    target_deg: float | None


@dataclass(frozen=True, slots=True)
class ServoState(ActuatorState):
    position_ticks: int
    speed_deg_s: float
    voltage_v: float
    current_a: float
    temperature_c: float
    load_fraction: float
    status: int
    moving: bool


@dataclass(frozen=True, slots=True)
class EncoderState(Record):
    ticks: int
    angle_deg: float


@dataclass(frozen=True, slots=True)
class IMUState(Record):
    frame: str
    accel_m_s2: Vec3
    gyro_rad_s: Vec3


@dataclass(frozen=True, slots=True)
class Event:
    kind: Kind
    data: Record
