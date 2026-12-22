import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from microban_control import BusError, CommandRejected
from microban_control.protocol import decode

from CoreService import RobotContext, RobotRuntime
from Workspace.Init.robot import build


class RuntimeTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.ctx = build()
        self.runtime = RobotRuntime(frequency=100)
        self.runtime.load_init(lambda: self.ctx)

    def writes(self) -> list[int]:
        frames = (decode(raw) for raw in self.ctx.sim.requests)
        return [f.servo_id for f in frames if f.code == 3 and f.data[0] == 42]

    def test_clock_priorities_and_lifecycle(self) -> None:
        seen: list[str] = []
        steps: list[float] = []
        elapsed: list[float] = []
        ctx, rt = self.ctx, self.runtime

        def ready(robot: RobotContext) -> None:
            if robot is ctx and all(d.latest for d in robot.devices):
                seen.append("ready")

        rt.on_ready.connect(ready)
        rt.connect_safety(lambda dt: seen.append("check"))
        rt.connect_control(lambda dt: seen.append("last"), priority=1)
        rt.connect_control(lambda dt: seen.append("first"), priority=-1)
        rt.connect_control(lambda dt: seen.append("second"), priority=-1)
        rt.stepped.connect(steps.append)
        rt.connect_stepped(elapsed.append, hz=30)
        rt.connect_stepped(lambda dt: seen.append("observer"), hz=10)
        rt.on_shutdown.once(lambda robot: seen.append("shutdown"))
        rt.start(seconds=1, root=self.root)
        self.assertEqual(seen[:6], ["ready", "check", "first", "second", "last", "observer"])
        self.assertEqual(seen[-1], "shutdown")
        self.assertEqual(seen.count("observer"), 10)
        self.assertEqual(steps, [0.01] * 100)
        self.assertEqual(len(elapsed), 30)
        self.assertEqual(elapsed[:4], [1 / 30, 0.04, 0.03, 0.03])
        self.assertTrue(all(d.closed for d in ctx.devices))
        self.assertTrue(rt.on_shutdown.destroyed)
        with self.assertRaises(RuntimeError):
            rt.start(root=self.root)

    def test_observer_error_is_isolated(self) -> None:
        rt, ctx = self.runtime, self.ctx

        def broken(dt: float) -> None:
            raise ValueError("bad display")

        subscription = rt.connect_stepped(broken)
        subscription.disconnect()
        self.assertFalse(subscription.connected)
        subscription.reconnect()
        rt.connect_control(lambda dt: ctx.knee.move_to_position(15), hz=50)
        with self.assertLogs("CoreService.scheduler", "ERROR"):
            rt.start(seconds=0.04, root=self.root)
        self.assertEqual(self.writes(), [1, 1])
        self.assertFalse(subscription.connected)
        self.assertFalse(ctx.sim.servos[1].enabled)

    def test_failed_control_discards_both_commands(self) -> None:
        rt, ctx = self.runtime, self.ctx
        rt.connect_control(lambda dt: ctx.knee.move_to_position(10))
        rt.connect_control(lambda dt: ctx.ankle.move_to_position(45))
        with self.assertRaises(CommandRejected):
            rt.start(seconds=0.1, root=self.root)
        self.assertEqual(self.writes(), [])
        folder = next(self.root.iterdir())
        summary = json.loads((folder / "summary.json").read_text())
        self.assertEqual(summary["status"], "interrupted")
        for motor in ctx.motors:
            self.assertTrue(motor.closed)
            self.assertEqual(summary["motors"][motor.name]["events"]["stopped"], 1)

    def test_stop_request_cancels_queued_motion(self) -> None:
        rt, ctx = self.runtime, self.ctx
        rt.connect_control(lambda dt: ctx.knee.move_to_position(12))
        rt.connect_control(lambda dt: rt.request_stop("pause"))
        folder = rt.start(seconds=0.1, root=self.root)
        self.assertEqual(self.writes(), [])
        self.assertEqual(json.loads((folder / "runtime.json").read_text())["stop_reason"], "pause")
        self.assertEqual(ctx.sim.now(), 0)

    def test_duplicate_writer_rejected(self) -> None:
        ctx, rt = self.ctx, self.runtime
        rt.connect_control(lambda dt: ctx.knee.move_to_position(12))
        rt.connect_control(lambda dt: ctx.knee.move_to_position(13))
        with self.assertRaisesRegex(RuntimeError, "Two commands"):
            rt.start(seconds=0.02, root=self.root)
        self.assertFalse(self.writes())

    def test_safety_failure_aborts_before_control(self) -> None:
        def fail(dt: float) -> None:
            raise LookupError("check failed")

        self.runtime.connect_safety(fail)
        self.runtime.connect_control(lambda dt: self.ctx.knee.move_to_position(2))
        with self.assertRaisesRegex(LookupError, "check failed"):
            self.runtime.start(seconds=0.05, root=self.root)
        self.assertFalse(self.writes())

    def test_bad_second_joint_blocks_first_write(self) -> None:
        self.ctx.sim.servos[2].status = 32
        self.runtime.connect_control(lambda dt: self.ctx.knee.move_to_position(15))
        with self.assertRaisesRegex(RuntimeError, "overload"):
            self.runtime.start(seconds=0.02, root=self.root)
        self.assertFalse(self.writes())

    def test_failed_stop_still_stops_other_motor(self) -> None:
        rt, ctx = self.runtime, self.ctx
        rt.connect_control(lambda dt: ctx.ankle.move_to_position(5))
        rt.connect_stepped(lambda dt: setattr(ctx.sim.servos[1], "online", False))
        with self.assertLogs("CoreService.runtime", "ERROR"), self.assertRaises(BusError):
            rt.start(seconds=0.04, root=self.root)
        self.assertFalse(ctx.sim.servos[2].enabled)
        self.assertTrue(all(d.closed for d in ctx.devices))

    def test_invalid_frequency_and_duration(self) -> None:
        for rate in (0, -2, 101):
            with self.assertRaises(ValueError):
                self.runtime.connect_stepped(print, hz=rate)
        with self.assertRaises(ValueError):
            self.runtime.start(seconds=0.015, root=self.root)
        with self.assertRaises(ValueError):
            RobotRuntime(simulation=False)
