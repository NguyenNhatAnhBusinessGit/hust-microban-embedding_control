import csv
import json
import math
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from microban_control import (
    STS3215,
    BusError,
    CommandRejected,
    ControlCommand,
    Encoder,
    ServoBus,
    ServoConfig,
    SimTransport,
    record_run,
)


class FixedOutput:
    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
        return 5.0

    def reset(self) -> None:
        pass


def rows(folder: Path) -> list[dict[str, str]]:
    with (folder / "samples.csv").open(newline="", encoding="utf-8") as csv_file:
        return list(csv.DictReader(csv_file))


class RunLogTests(unittest.TestCase):
    def setUp(self) -> None:
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.sim = SimTransport()
        bus = ServoBus(self.sim)
        self.a = STS3215(bus, ServoConfig(1, name="knee"), clock=self.sim.now)
        self.b = STS3215(bus, ServoConfig(2, name="ankle"), clock=self.sim.now)

    def test_distinguishes_goal_and_command_without_extra_reads(self) -> None:
        with record_run(self.a, self.b, root=self.root, step_s=0.02) as folder:
            self.a.step_control(FixedOutput(), 30, 0.02)
            self.b.move_to_position(10)
            self.sim.advance(0.02)
            self.a.step_control(FixedOutput(), 15, 0.02)
            self.b.poll()
            self.sim.advance(0.02)
            self.a.poll()
            self.assertIsInstance(self.a.last_command, ControlCommand)
            self.assertTrue((folder / "events.jsonl").read_text())
        self.assertEqual(len(self.sim.requests), 8)
        self.assertEqual(self.a.events.listener_count, 0)
        self.assertFalse(self.a.closed)
        knee = [r for r in rows(folder) if r["device"] == "knee"]
        self.assertEqual([r["goal_deg"] for r in knee], ["", "30", "15"])
        self.assertEqual([r["command_deg"] for r in knee], ["", "5.0", "5.0"])
        self.assertEqual(knee[0]["error_deg"], "")
        self.assertEqual(knee[-1]["controller"], "FixedOutput")
        errors = [
            goal - float(r["position_deg"]) for goal, r in zip([30, 15], knee[1:], strict=True)
        ]
        stats = json.loads((folder / "summary.json").read_text())["motors"]
        self.assertAlmostEqual(stats["knee"]["rmse_deg"], math.sqrt(sum(e**2 for e in errors) / 2))
        self.assertEqual(stats["ankle"]["tracked_samples"], 1)
        self.assertEqual(stats["knee"]["tracked_samples"], 2)
        journal = [json.loads(s) for s in (folder / "events.jsonl").read_text().splitlines()]
        self.assertEqual(journal[1]["data"]["goal_deg"], 30)
        self.assertEqual(journal[1]["data"]["measured_deg"], 0)
        self.assertEqual(journal[1]["data"]["target_deg"], 5)

    def test_fault_window_and_recovery(self) -> None:
        encoder = Encoder("encoder", clock=self.sim.now)
        with record_run(self.a, encoder, root=self.root) as folder:
            encoder.update(2048)
            with self.assertRaises(CommandRejected):
                self.a.move_to_position(100)
            for status in (32, 32, 0):
                self.sim.servos[1].status = status
                self.a.poll()
                self.sim.advance(0.02)
        self.assertEqual([r["faults"] for r in rows(folder)], ["overload", "overload", ""])
        counts = json.loads((folder / "summary.json").read_text())["motors"]["knee"]
        self.assertEqual(counts["events"], {"sample": 3, "limit": 1, "fault": 1, "recovered": 1})
        self.assertEqual(counts["faulted_samples"], 2)
        self.assertIsNone(counts["rmse_deg"])
        self.assertIn("encoder", (folder / "events.jsonl").read_text())

    def test_failed_read_preserves_evidence_and_exception(self) -> None:
        with self.assertRaises(BusError), record_run(self.a, root=self.root) as folder:
            self.a.poll()
            self.sim.servos[1].online = False
            self.a.poll()
        summary = json.loads((folder / "summary.json").read_text())
        self.assertEqual(summary["status"], "interrupted")
        self.assertEqual(summary["exception"], "BusError")
        self.assertEqual(summary["motors"]["knee"]["events"]["fault"], 1)
        self.assertEqual(len(rows(folder)), 1)
        self.assertTrue((folder / "report.html").exists())
        self.assertFalse(self.a.events.listener_count)

    def test_empty_and_separate_runs(self) -> None:
        with record_run(self.a, root=self.root, label="</script>test") as first:
            pass
        with record_run(self.a, root=self.root) as second:
            self.a.poll()
        self.assertNotEqual(first, second)
        report = (first / "report.html").read_text(encoding="utf-8")
        self.assertNotIn("</script>test", report)
        self.assertNotIn("__RUN_DATA__", report)
        self.assertEqual(rows(first), [])
        self.assertEqual(len(rows(second)), 1)
        self.assertEqual(self.a.events.listener_count, 0)
