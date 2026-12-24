"""Source labels and loading saved runs. All servos and files are temporary."""

import json
import unittest
from collections.abc import Callable
from dataclasses import fields
from pathlib import Path
from tempfile import TemporaryDirectory

from microban_control import (
    IMU,
    STS3215,
    BusError,
    CommandRejected,
    ControlCommand,
    DeviceGroup,
    Encoder,
    Event,
    FaultCode,
    JointTrace,
    Kind,
    Motion,
    ServoBus,
    ServoConfig,
    SimTransport,
    Source,
    load_run,
    record_run,
)
from microban_control.runreader import _PAYLOADS


class Hold:
    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
        return goal_deg

    def reset(self) -> None:
        pass


class Wire:
    """A connection that does not reveal what is on the other end, like a serial port."""

    def __init__(self, sim: SimTransport) -> None:
        self.exchange: Callable[[bytes], bytes] = sim.exchange


class RunCase(unittest.TestCase):
    def setUp(self) -> None:
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.sim = SimTransport((1, 2))
        self.knee = STS3215(ServoBus(self.sim), ServoConfig(1, name="knee"), clock=self.sim.now)
        self.wired = STS3215(ServoBus(Wire(self.sim)), ServoConfig(2), clock=self.sim.now)


class SourceTests(RunCase):
    def test_virtual_servos_label_themselves_everywhere(self) -> None:
        with record_run(self.knee, root=self.root) as folder:
            self.knee.poll()
        for name in ("profiles.json", "summary.json"):
            self.assertEqual(json.loads((folder / name).read_text())["source"], "simulation")
        self.assertEqual(load_run(folder).source, "simulation")

    def test_unknown_connection_must_be_labelled_before_a_folder_exists(self) -> None:
        for motors in ((self.wired,), (self.knee, self.wired)):
            with (
                self.subTest(motors=len(motors)),
                self.assertRaisesRegex(ValueError, 'source="bench"'),
                record_run(*motors, root=self.root),
            ):
                self.fail("The run must not start")
        self.assertEqual(list(self.root.iterdir()), [])

    def test_real_label_reaches_every_file(self) -> None:
        with record_run(self.wired, root=self.root, source="bench") as folder:
            self.wired.poll()
        for name in ("profiles.json", "summary.json"):
            self.assertEqual(json.loads((folder / name).read_text())["source"], "bench")
        self.assertIn('"source":"bench"', (folder / "report.html").read_text(encoding="utf-8"))
        self.assertEqual(load_run(folder).source, "bench")

    def test_simulated_servo_cannot_pose_as_real(self) -> None:
        for motors in ((self.knee,), (self.knee, self.wired)):
            with (
                self.subTest(motors=len(motors)),
                self.assertRaisesRegex(ValueError, "cannot be logged"),
                record_run(*motors, root=self.root, source="bench"),
            ):
                self.fail("The run must not start")
        self.assertEqual(list(self.root.iterdir()), [])
        with record_run(self.knee, root=self.root, source="synthetic") as folder:
            pass
        self.assertEqual(load_run(folder).source, "synthetic")

    def test_joint_trial_carries_its_label(self) -> None:
        source: Source = "bench"
        trace = JointTrace(self.wired.name, source=source)
        self.wired.events.connect(trace.record)
        self.wired.move_to_position(5)
        for _ in range(3):
            self.sim.advance(0.02)
            self.wired.poll()
        trace.export(self.root / "trial.json", joint="L_J6_Ankle_Roll", suggested_id=16, run="r")
        self.assertEqual(json.loads((self.root / "trial.json").read_text())["source"], "bench")
        with self.assertRaisesRegex(ValueError, "Unknown data source"):
            JointTrace("knee", source="real")  # type: ignore[arg-type]


class ReaderTests(RunCase):
    def record_everything(self) -> tuple[Path, list[Event]]:
        """Produce every kind of event except a close, which ends the recording."""
        encoder = Encoder("knee-encoder", clock=self.sim.now)
        imu = IMU("pelvis-imu", clock=self.sim.now)
        seen: list[Event] = []
        group = DeviceGroup("test", self.knee, encoder, imu)
        group.events.connect(seen.append)
        with record_run(
            self.knee, encoder, imu, root=self.root, label="Trial A", step_s=0.02
        ) as folder:
            self.knee.move_to_position(3)
            for _ in range(10):
                self.sim.advance(0.02)
                encoder.update(self.knee.poll().position_ticks)
                imu.update((0.1, 0, 9.8), (0, 0.25, 0))
            self.knee.step_control(Hold(), 6.5, 0.02)
            with self.assertRaises(CommandRejected):
                self.knee.move_to_position(100)
            with self.assertRaises(CommandRejected):
                self.knee.move_to_position(float("nan"))
            for status in (32, 0):
                self.sim.servos[1].status = status
                self.knee.poll()
            self.knee.stop()
        group.close()
        return folder, seen

    def test_loaded_events_equal_the_ones_that_were_logged(self) -> None:
        folder, seen = self.record_everything()
        run = load_run(folder)
        self.assertEqual(list(run.events), seen)
        self.assertEqual({e.kind for e in seen}, set(Kind) - {Kind.CLOSED})
        self.assertEqual((run.label, run.status, run.step_s), ("Trial A", "complete", 0.02))
        self.assertEqual([c.target_deg for c in run.commands["knee"]], [3, 6.5])
        self.assertIsInstance(run.commands["knee"][1], ControlCommand)
        self.assertEqual(run.samples["knee"][-1], self.knee.latest)
        self.assertEqual(len(run.encoders["knee-encoder"]), 10)
        self.assertEqual(run.imus["pelvis-imu"][0].gyro_rad_s, (0, 0.25, 0))
        faults = [e.data for e in run.events if e.kind is Kind.FAULT]
        self.assertIs(getattr(faults[0], "code", None), FaultCode.OVERLOAD)

    def test_every_event_kind_has_an_unambiguous_payload(self) -> None:
        self.assertEqual(set(_PAYLOADS), set(Kind))
        for kind, group in _PAYLOADS.items():
            names = [frozenset(f.name for f in fields(cls)) for cls in group]
            self.assertEqual(len(set(names)), len(names), kind)

    def test_motor_without_readings_is_still_listed(self) -> None:
        with record_run(self.wired, root=self.root, source="bench") as folder:
            pass
        run = load_run(str(folder))
        self.assertEqual((run.samples, run.commands), ({"sts-2": ()}, {"sts-2": ()}))
        self.assertEqual((run.events, run.imus, run.step_s), ((), {}, None))

    def test_interrupted_and_crashed_runs_load(self) -> None:
        with self.assertRaises(BusError), record_run(self.knee, root=self.root) as folder:
            self.knee.move_to_position(4)
            self.sim.servos[1].online = False
            self.knee.poll()
        run = load_run(folder)
        self.assertEqual(run.status, "interrupted")
        self.assertEqual(run.commands["knee"], (Motion("knee", 0.0, 4),))

        # A killed process leaves no summary and may cut the last line in half.
        (folder / "summary.json").unlink()
        journal = folder / "events.jsonl"
        text = journal.read_text(encoding="utf-8")
        journal.write_text(text[:-25], encoding="utf-8")
        partial = load_run(folder)
        self.assertEqual(partial.status, "partial")
        self.assertEqual(partial.events, run.events[:-1])

    def test_damaged_or_mixed_runs_are_refused(self) -> None:
        folder, _ = self.record_everything()
        journal, setup, summary = (
            folder / name for name in ("events.jsonl", "profiles.json", "summary.json")
        )
        original = {p: p.read_text(encoding="utf-8") for p in (journal, setup, summary)}
        first = original[journal].split("\n")[0]
        cases = (
            (journal, original[journal][:-25], "cut off"),
            (journal, original[journal].replace(first, first[:-9], 1), "line 1"),
            (journal, original[journal].replace('"sample"', '"wobble"', 1), "line 1.*wobble"),
            (journal, original[journal].replace('"position_deg"', '"angle"', 1), "line 1.*fields"),
            (
                journal,
                original[journal].replace('"position_deg": 0.0', '"position_deg": NaN', 1),
                "NaN",
            ),
            (journal, original[journal].replace('"overload"', '"gremlin"', 1), "gremlin"),
            (setup, original[setup].replace('"simulation"', '"bench"', 1), "disagree"),
            (setup, original[setup].replace('"source"', '"origin"', 1), "Unknown data source"),
            (setup, original[setup].replace('"servos"', '"motors"', 1), "recorded servos"),
        )
        for path, text, message in cases:
            with self.subTest(message=message):
                self.assertNotEqual(text, original[path])
                path.write_text(text, encoding="utf-8")
                with self.assertRaisesRegex(ValueError, message):
                    load_run(folder)
                path.write_text(original[path], encoding="utf-8")
        self.assertEqual(load_run(folder).status, "complete")
        with self.assertRaises(FileNotFoundError):
            load_run(self.root / "missing")


if __name__ == "__main__":
    unittest.main()
