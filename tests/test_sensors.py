import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from microban_control import (
    IMU,
    STS3215,
    DeviceGroup,
    Encoder,
    EncoderProfile,
    Event,
    EventLog,
    FaultCode,
    IMUProfile,
    JointTrace,
    Kind,
    ServoBus,
    ServoConfig,
    SimTransport,
)
from objects.actuator import STS3215 as StarterServo
from utilities.controls import ActuatorLimitProfile, ActuatorProfile, PIDProfile


class DeviceTests(unittest.TestCase):
    def test_starter_imports_and_profiles(self) -> None:
        self.assertIs(STS3215, StarterServo)
        pid = PIDProfile("demo", 1, 0, 0)
        limits = ActuatorLimitProfile("angle", -10, 10)
        profile = ActuatorProfile("student", pid, limits)
        self.assertIs(profile.pid_profile, pid)
        self.assertIs(profile.limit_profile, limits)

    def test_encoder_and_missing_samples(self) -> None:
        sim = SimTransport()
        enc = Encoder("enc", EncoderProfile(4096, 2048, -1), clock=sim.now)
        observed = enc.update(2304)
        self.assertEqual(observed.angle_deg, -22.5)
        with self.assertRaises(ValueError):
            enc.update(4096)
        self.assertIs(enc.latest, observed)
        self.assertEqual(enc.faults[0].code, FaultCode.OUT_OF_RANGE)
        enc.update(2048)
        self.assertFalse(enc.faults)

    def test_imu_bias_range_and_invalid(self) -> None:
        imu = IMU("body", IMUProfile(gyro_bias_rad_s=(0, 0, 1)))
        sample = imu.update((0, 0, 9.8), (0, 0, 2))
        self.assertEqual(sample.gyro_rad_s, (0, 0, 1))
        with self.assertRaises(ValueError):
            imu.update((0, 0, 9.8), (50, 0, 0))
        with self.assertRaises(ValueError):
            imu.update((float("nan"), 0, 9.8), (1, 0, 0))
        self.assertIs(sample, imu.latest)
        imu.update((0, 0, 9.8), (0, 0, 0))
        self.assertFalse(imu.faults)

    def test_group_staleness_and_detach(self) -> None:
        sim = SimTransport()
        enc = Encoder("encoder", clock=sim.now)
        imu = IMU("imu", clock=sim.now)
        with self.assertRaises(ValueError):
            DeviceGroup("body", enc, enc)
        rig = DeviceGroup("body", enc, imu)
        events: list[Event] = []
        rig.events.connect(events.append)
        sim.advance(0.6)
        rig.check_health()
        rig.check_health()
        self.assertEqual([e.kind for e in events], [Kind.FAULT, Kind.FAULT])
        enc.update(0)
        self.assertEqual([e.kind for e in events[-2:]], [Kind.RECOVERED, Kind.SAMPLE])
        self.assertEqual(len(imu.faults), 1)
        rig.close()
        enc.update(1)
        self.assertEqual(enc.events.listener_count, 0)
        self.assertFalse(enc.closed)

    def test_journal_plot_and_isolated_samples(self) -> None:
        sim = SimTransport()
        servo = STS3215(ServoBus(sim), ServoConfig(1), clock=sim.now)
        trace = JointTrace(servo.name, source="simulation")
        servo.events.connect(trace.record)
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root / "events.jsonl"
            with EventLog(path, servo):
                servo.move_to_position(7)
                for _ in range(5):
                    sim.advance(0.02)
                    servo.poll()
                servo.stop()
            events = [json.loads(s) for s in path.read_text().splitlines()]
            self.assertEqual(events[-1]["kind"], "stopped")
            self.assertEqual(sum(e["kind"] == "reached" for e in events), 1)
            with self.assertRaises(FileExistsError):
                EventLog(path, servo)
            trace.export(root / "trial.json", joint="R_J4_Knee_Pitch", suggested_id=24, run="test")
            data = json.loads((root / "trial.json").read_text())
            self.assertEqual(len(data["samples"]), 5)
            self.assertIsNone(data["samples"][0]["applied_Nm"])
            trace.plot(root / "plot.svg")
            chart = ElementTree.parse(root / "plot.svg")
            self.assertEqual(len(chart.findall(".//{http://www.w3.org/2000/svg}polyline")), 2)
