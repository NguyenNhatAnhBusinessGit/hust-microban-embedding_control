"""Offline-first devices. No connection is opened at import time."""

from equations import CalibrationProfile

from .actuator import Actuator, CommandRejected
from .bus import ServoBus
from .config import ServoConfig
from .controller import ControlLoop, DeviceGroup, PIDLoop
from .dashboard import LiveDashboard
from .device import Device, EventSource
from .events import (
    ActuatorState,
    ControlCommand,
    EncoderState,
    Event,
    Fault,
    FaultCode,
    IMUState,
    Kind,
    Motion,
    Record,
    Rejection,
    ServoState,
    Source,
)
from .graph import Graph, Graphs
from .hardware import Hardware, ServoLink, ServoRig, connect
from .port import COMMON_IDS, GateError, MotionPermit, ServoPort
from .profiles import (
    C018,
    PRACTICE,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    ActuatorControlProfile,
    ActuatorLimitProfile,
    ActuatorProfile,
    EncoderProfile,
    IMUProfile,
    MonitorProfile,
    MotorSpec,
    PIDProfile,
    Vec3,
)
from .protocol import BusError
from .runlog import record_run
from .runreader import RecordedRun, load_run
from .sensors import IMU, Encoder
from .servo import STS3215
from .simulation import SimTransport, VirtualServo
from .telemetry import EventLog, JointTrace, Stopwatch
from .transport import SerialStream, SerialTransport, Transport

__all__ = [
    "Actuator",
    "CalibrationProfile",
    "CommandRejected",
    "ServoBus",
    "ServoConfig",
    "ControlLoop",
    "DeviceGroup",
    "PIDLoop",
    "Device",
    "EventSource",
    "ActuatorState",
    "ControlCommand",
    "EncoderState",
    "Event",
    "Fault",
    "FaultCode",
    "IMUState",
    "Kind",
    "Motion",
    "Record",
    "Rejection",
    "ServoState",
    "Source",
    "C018",
    "PRACTICE",
    "V1_LEFT_ANKLE",
    "V1_RIGHT_KNEE",
    "ActuatorControlProfile",
    "ActuatorLimitProfile",
    "ActuatorProfile",
    "EncoderProfile",
    "IMUProfile",
    "MonitorProfile",
    "MotorSpec",
    "PIDProfile",
    "Vec3",
    "BusError",
    "Encoder",
    "IMU",
    "STS3215",
    "SimTransport",
    "Stopwatch",
    "VirtualServo",
    "record_run",
    "RecordedRun",
    "load_run",
    "Graph",
    "Graphs",
    "LiveDashboard",
    "EventLog",
    "JointTrace",
    "Transport",
    "SerialTransport",
    "SerialStream",
    "COMMON_IDS",
    "GateError",
    "MotionPermit",
    "ServoPort",
    "Hardware",
    "ServoLink",
    "ServoRig",
    "connect",
]
