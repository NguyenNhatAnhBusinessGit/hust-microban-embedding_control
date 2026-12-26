"""Tick timing on a fake real-time clock, so every expected number is exact."""

import gc
import io
import json
import sys
import time
import unittest
from collections.abc import Callable
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any
from unittest.mock import patch

from microban_control import Event, load_run
from microban_control.runlog import _Recorder

import main as launcher
from CoreService import Benchmark, RobotContext, RobotRuntime, TickTiming
from CoreService.timing import PARTS, percentile
from tools import benchmark as tool
from Workspace.Init.biped import build_biped


class FakeTime:
    """Only sleeping and explicit work move this clock."""

    def __init__(self) -> None:
        self.now = 100.0
        self.slept = 0.0

    def clock(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds
        self.slept += seconds

    def work(self, ms: float) -> None:
        self.now += ms / 1000


class TimingTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.time = FakeTime()

    def run_ticks(
        self,
        prepare: Callable[[RobotContext, RobotRuntime], object],
        *,
        ticks: int = 10,
        paced: bool = True,
    ) -> tuple[list[TickTiming], Benchmark]:
        ctx = build_biped()
        runtime = RobotRuntime(clock=self.time.clock, sleep=self.time.sleep)
        runtime.load_init(lambda: ctx)
        bench = Benchmark(runtime.frequency)
        runtime.timed.connect(bench.add)
        prepare(ctx, runtime)
        runtime.start(ticks / 100, root=self.root, paced=paced)
        return bench.ticks, bench

    def test_each_part_gets_its_own_time(self) -> None:
        def prepare(ctx: RobotContext, runtime: RobotRuntime) -> None:
            exchange, advance = ctx.sim.exchange, ctx.sim.advance

            def slow_exchange(request: bytes) -> bytes:
                self.time.work(0.1)
                return exchange(request)

            def slow_advance(seconds: float) -> None:
                self.time.work(0.5)
                advance(seconds)

            for target, name, fake in (
                (ctx.sim, "exchange", slow_exchange),
                (ctx.sim, "advance", slow_advance),
            ):
                patcher = patch.object(target, name, fake)
                patcher.start()
                self.addCleanup(patcher.stop)

            def control(dt_s: float) -> None:
                self.time.work(2)
                assert ctx.body is not None
                ctx.body.home()

            runtime.connect_control(control, hz=50)
            runtime.connect_stepped(lambda dt: self.time.work(0.25))

        ticks, _ = self.run_ticks(prepare)
        self.assertEqual(len(ticks), 10)
        for index, tick in enumerate(ticks):
            busy = index % 2 == 0
            with self.subTest(tick=index):
                self.assertAlmostEqual(tick.time_s, index / 100)
                self.assertAlmostEqual(tick.read_ms, 1.2)
                self.assertAlmostEqual(tick.control_ms, 2 if busy else 0)
                self.assertAlmostEqual(tick.write_ms, 1.2 if busy else 0)
                self.assertAlmostEqual(tick.observe_ms, 0.25)
                self.assertAlmostEqual(tick.simulate_ms, 0.5)
                self.assertAlmostEqual(tick.work_ms, 5.15 if busy else 1.95)
                self.assertAlmostEqual(tick.late_ms, 0)
                self.assertFalse(tick.missed)

    def test_recording_is_counted_as_log_and_nowhere_else(self) -> None:
        def prepare(ctx: RobotContext, runtime: RobotRuntime) -> None:
            real = _Recorder.record

            def slow_record(recorder: _Recorder, event: Event) -> None:
                self.time.work(0.1)
                real(recorder, event)

            patcher = patch.object(_Recorder, "record", slow_record)
            patcher.start()
            self.addCleanup(patcher.stop)

        ticks, _ = self.run_ticks(prepare)
        for tick in ticks:
            self.assertAlmostEqual(tick.log_ms, 1.4)  # 12 servos, the encoder and the IMU.
            self.assertAlmostEqual(tick.work_ms, 1.4)

    def test_a_slow_disk_does_not_delay_a_tick_or_lose_events(self) -> None:
        real, calls = json.dumps, 0

        def slow_dumps(*args: Any, **kwargs: Any) -> str:
            nonlocal calls
            calls += 1
            if calls == 20:
                time.sleep(0.3)
            return real(*args, **kwargs)

        ctx, runtime = build_biped(), RobotRuntime()
        runtime.load_init(lambda: ctx)
        bench = Benchmark(100)
        runtime.timed.connect(bench.add)
        with patch("microban_control.telemetry.json.dumps", slow_dumps):
            path = runtime.start(0.1, root=self.root)
        self.assertLess(max(t.work_ms for t in bench.ticks), 200)
        run = load_run(path)
        self.assertEqual(run.status, "complete")
        # One reading per tick and one more at shutdown.
        self.assertEqual({len(s) for s in run.samples.values()}, {11})

    def test_a_failed_disk_is_reported_after_the_motors_stop(self) -> None:
        ctx, runtime = build_biped(), RobotRuntime()
        runtime.load_init(lambda: ctx)
        stopped: list[Event] = []
        assert ctx.body is not None
        ctx.body.right.knee.pitch.events.when(lambda e: e.kind == "stopped", stopped.append)
        with (
            patch("microban_control.telemetry.json.dumps", side_effect=OSError("disk full")),
            self.assertLogs("microban_control.telemetry", "ERROR") as logs,
            self.assertRaisesRegex(OSError, "disk full"),
        ):
            runtime.start(0.1, root=self.root)
        self.assertEqual(len(stopped), 1)
        self.assertEqual(len(logs.output), 1)

    def test_garbage_collector_is_off_only_during_a_paced_run(self) -> None:
        for paced, crash in ((True, False), (True, True), (False, False)):
            with self.subTest(paced=paced, crash=crash):
                seen: list[bool] = []

                def prepare(
                    ctx: RobotContext,
                    runtime: RobotRuntime,
                    seen: list[bool] = seen,
                    crash: bool = crash,
                ) -> None:
                    def control(dt_s: float) -> None:
                        seen.append(gc.isenabled())
                        if crash:
                            raise RuntimeError("controller failed")

                    runtime.connect_control(control)

                if crash:
                    with self.assertRaisesRegex(RuntimeError, "controller failed"):
                        self.run_ticks(prepare, paced=paced)
                else:
                    self.run_ticks(prepare, paced=paced)
                self.assertEqual(set(seen), {not paced})
                self.assertTrue(gc.isenabled())

    def test_one_slow_tick_is_missed_and_the_next_starts_late(self) -> None:
        def prepare(ctx: RobotContext, runtime: RobotRuntime) -> None:
            runtime.connect_control(lambda dt: self.time.work(14 if runtime.tick == 3 else 2))

        ticks, bench = self.run_ticks(prepare)
        self.assertEqual([t.missed for t in ticks], [i == 3 for i in range(10)])
        self.assertAlmostEqual(ticks[4].late_ms, 4)
        self.assertAlmostEqual(ticks[5].late_ms, 0)
        result = bench.result()
        self.assertEqual((result.missed, result.kept_up), (1, False))
        self.assertAlmostEqual(result.actual_hz, 100)
        self.assertAlmostEqual(result.longest_gap_ms, 14)
        self.assertAlmostEqual(result.parts_ms["control"].worst, 14)
        self.assertAlmostEqual(result.parts_ms["control"].typical, 2)

    def test_too_much_work_shows_the_rate_it_really_reached(self) -> None:
        def prepare(ctx: RobotContext, runtime: RobotRuntime) -> None:
            runtime.connect_control(lambda dt: self.time.work(20))

        _, bench = self.run_ticks(prepare)
        result = bench.result()
        self.assertAlmostEqual(result.actual_hz, 50)
        self.assertEqual(result.missed, 10)

    def test_an_unpaced_run_never_waits_or_reports_lateness(self) -> None:
        def prepare(ctx: RobotContext, runtime: RobotRuntime) -> None:
            runtime.connect_control(lambda dt: self.time.work(20))

        ticks, _ = self.run_ticks(prepare, paced=False)
        self.assertEqual(self.time.slept, 0)
        self.assertEqual({(t.late_ms, t.missed) for t in ticks}, {(0.0, False)})

    def test_percentile_is_a_value_that_occurred(self) -> None:
        values = [float(v) for v in range(100, 0, -1)]
        self.assertEqual([percentile(values, p) for p in (1, 50, 99, 100)], [1, 50, 99, 100])
        self.assertEqual(percentile([7.0], 50), 7)
        for bad in (0, 101):
            with self.assertRaises(ValueError):
                percentile(values, bad)
        with self.assertRaises(ValueError):
            percentile([], 50)
        with self.assertRaisesRegex(RuntimeError, "two ticks"):
            Benchmark(100).result()


class ToolTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_benchmark_saves_numbers_and_plots(self) -> None:
        out = io.StringIO()
        with (
            patch.object(sys, "argv", ["benchmark", "--seconds", "0.5"]),
            patch.object(tool, "ROOT", self.root),
            redirect_stdout(out),
        ):
            tool.main()
        (folder,) = (self.root / "runs").iterdir()
        data = json.loads((folder / "benchmark.json").read_text(encoding="utf-8"))
        self.assertEqual((data["ticks"], data["wanted_hz"], data["policy"]), (50, 100, None))
        self.assertEqual(set(data["parts_ms"]), set(PARTS))
        self.assertIn("Real cable time is not included", out.getvalue())
        graphs = json.loads((folder / "graphs.json").read_text(encoding="utf-8"))
        tick = next(g for g in graphs if g["name"] == "Tick time (real)")
        self.assertEqual(set(tick["series"]), {"whole tick", *PARTS})
        self.assertEqual(len(tick["series"]["whole tick"]), 50)

    def test_main_runs_twelve_joints_without_mujoco(self) -> None:
        with (
            patch.dict(sys.modules, {"mujoco": None}),
            patch.object(sys, "argv", ["main.py", "--no-physics", "--seconds", "0.2"]),
            patch.object(launcher, "__file__", str(self.root / "main.py")),
            redirect_stdout(io.StringIO()),
        ):
            launcher.main()
        (folder,) = (self.root / "runs").iterdir()
        motors = json.loads((folder / "summary.json").read_text(encoding="utf-8"))["motors"]
        self.assertEqual(len(motors), 12)
        self.assertEqual({m["events"]["commanded"] for m in motors.values()}, {10})


if __name__ == "__main__":
    unittest.main()
