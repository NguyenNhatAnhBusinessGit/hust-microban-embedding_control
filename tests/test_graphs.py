"""Graph, live session and simulated workspace integration without hardware."""

import io
import json
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from microban_control import Graphs, LiveDashboard, Record, ServoConfig, record_run
from microban_control.protocol import decode
from microban_signals import Signal

from CoreService import RobotRuntime
from Workspace.Init.robot import build


class GraphTests(unittest.TestCase):
    def test_timestamp_order_and_independent_series(self) -> None:
        graphs = Graphs()
        graph = graphs.create_graph("Speed", unit="°/s")
        graph.add_value(0.1, 30, series="knee")
        graph.add_value(0, -5, series="ankle")
        graph.add_value(0.1, 35, series="knee")
        view = graphs.snapshot(1)
        self.assertEqual(view[0]["series"], {"knee": [(0.1, 35)], "ankle": [(0, -5)]})
        graph.add_value(0.25, 0, series="knee")
        self.assertEqual(view[0]["series"], {"knee": [(0.1, 35)], "ankle": [(0, -5)]})
        self.assertEqual(graph.unit, "°/s")
        with self.assertRaisesRegex(ValueError, "backwards"):
            graph.add_value(0, 10, series="knee")
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            graphs.create_graph("Speed")
        with self.assertRaises(ValueError):
            graphs.create_graph(" ")
        for t, v in [(float("nan"), 1), (0, float("inf")), (0, False)]:
            with self.assertRaises(ValueError):
                graph.add_value(t, v)
        with self.assertRaises(ValueError):
            graph.add_value(1, 0, series=" ")

    def test_signal_lifetime_and_isolation(self) -> None:
        signal = Signal[Record]()
        graphs = Graphs()
        graph = graphs.create_graph("Age")
        first = graph.plot(signal, lambda r: r.time_s * 2)
        signal.fire(Record("sensor", 0.01))
        first.disconnect()
        signal.fire(Record("sensor", 0.02))
        graph.plot(signal, lambda r: r.time_s)
        graphs.close()
        graphs.close()
        self.assertEqual(signal.listener_count, 0)
        self.assertEqual(graph.snapshot()["series"], {"Value": [(0.01, 0.02)]})
        with self.assertRaises(RuntimeError):
            graph.add_value(0.03, 5)
        with self.assertRaises(RuntimeError):
            graphs.create_graph("new")
        self.assertEqual(Graphs().snapshot(), [])


class WorkspaceGraphTests(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_extra_servo_is_registered_and_recorded_without_extra_io(self) -> None:
        ctx = build((ServoConfig(3, name="hip"),))
        hip = ctx.motor("hip")
        with self.assertRaises(KeyError):
            ctx.motor("missing")
        rt = RobotRuntime()
        rt.load_init(lambda: ctx)
        rt.load_systems("Workspace.Systems")
        rt.connect_control(lambda dt: hip.move_to_position(12), hz=50)
        custom = rt.graphs.create_graph("Hip feedback", unit="°")
        custom.plot(hip.sampled, lambda sample: sample.position_deg, series=hip.name)
        with redirect_stdout(io.StringIO()):
            folder = rt.start(seconds=0.04, root=self.root)
        report = (folder / "report.html").read_text(encoding="utf-8")
        payload = json.loads(report.split('type="application/json">')[1].split("</script>")[0])
        graphs = json.loads((folder / "graphs.json").read_text(encoding="utf-8"))
        self.assertEqual(payload["graphs"], graphs)
        plots = {g["name"]: g["series"] for g in graphs}
        rows = [r for r in payload["samples"] if r["device"] == "hip"]
        self.assertEqual(
            plots["Hip feedback"]["hip"], [[r["time_s"], r["position_deg"]] for r in rows]
        )
        self.assertEqual(
            plots["Joint speed"]["hip"], [[r["time_s"], r["speed_deg_s"]] for r in rows]
        )
        self.assertEqual(set(plots["Joint speed"]), {"knee", "ankle", "hip"})
        self.assertEqual(plots["Command error"]["hip"][0][0], 0.01)
        self.assertIsNone(rows[0]["command_deg"])
        self.assertEqual(rows[-1]["command_deg"], 12)
        self.assertEqual(rows[-1]["servo_id"], 3)
        self.assertEqual(len(rows), 5)
        frames = [decode(raw) for raw in ctx.sim.requests]
        self.assertEqual(sum(f.code == 2 for f in frames), 15)
        self.assertEqual(payload["summary"]["motors"]["hip"]["events"]["commanded"], 2)
        self.assertTrue(hip.closed)
        self.assertFalse(ctx.sim.servos[3].enabled)

    def test_duplicate_id_or_name_cannot_start_control(self) -> None:
        with self.assertRaises(ValueError):
            build((ServoConfig(1, name="hip"),))
        ctx = build((ServoConfig(3, name="knee"),))
        rt = RobotRuntime()
        rt.load_init(lambda: ctx)
        with self.assertRaisesRegex(ValueError, "Duplicate device name"):
            rt.start(seconds=0.01, root=self.root)
        self.assertFalse(ctx.sim.requests)
        self.assertTrue(all(m.closed for m in ctx.motors))

    def test_interruption_saves_partial_graph_and_disconnects_external_signal(self) -> None:
        rt = RobotRuntime()
        rt.load_init(build)
        signal = Signal[Record]()
        name = "</script><b>unsafe</b>"
        graph = rt.graphs.create_graph(name)
        graph.plot(signal, lambda r: r.time_s)

        def fail(dt: float) -> None:
            signal.fire(Record("external", dt))
            raise ValueError("test")

        rt.connect_control(fail)
        with self.assertRaisesRegex(ValueError, "test"):
            rt.start(root=self.root)
        folder = next(self.root.iterdir())
        self.assertEqual(signal.listener_count, 0)
        self.assertNotIn(name, (folder / "report.html").read_text(encoding="utf-8"))
        self.assertEqual(
            json.loads((folder / "graphs.json").read_text())[0]["series"]["Value"], [[0.01, 0.01]]
        )
        self.assertEqual(json.loads((folder / "summary.json").read_text())["status"], "interrupted")

    def test_live_read_only_window_then_full_history(self) -> None:
        ctx = build()
        for device in ctx.devices:
            self.addCleanup(device.close)
        graphs = Graphs()
        self.addCleanup(graphs.close)
        graph = graphs.create_graph("Ticks")
        graph.plot(ctx.knee.sampled, lambda r: r.position_ticks)
        with LiveDashboard() as live:
            url = live.url
            self.assertTrue(url.startswith("http://127.0.0.1:"))
            with urlopen(url, timeout=2) as response:
                self.assertIn(b'fetch("/data"', response.read())
            with self.assertRaises(HTTPError) as missing:
                urlopen(url + "profiles.json", timeout=2)
            self.assertEqual(missing.exception.code, 404)
            with self.assertRaises(HTTPError) as wrong:
                urlopen(Request(url, headers={"Host": "example.org"}), timeout=2)
            self.assertEqual(wrong.exception.code, 403)
            with record_run(ctx.knee, root=self.root, graphs=graphs, live=live) as folder:
                for _ in range(504):
                    ctx.knee.poll()
                    ctx.sim.advance(0.01)
                with urlopen(url + "data", timeout=2) as response:
                    data = json.load(response)
                self.assertTrue(live.wait_for_viewer(0))
                self.assertEqual(data["summary"]["status"], "running")
                self.assertEqual(len(data["samples"]), 500)
                self.assertEqual(len(data["graphs"][0]["series"]["Value"]), 500)
                self.assertAlmostEqual(data["samples"][0]["time_s"], 0.04)
                self.assertFalse((folder / "report.html").exists())
            with urlopen(url + "data", timeout=2) as response:
                final = json.load(response)
            self.assertEqual(final["summary"]["status"], "complete")
            self.assertEqual(len(final["samples"]), 504)
            self.assertEqual(final["graphs"], json.loads((folder / "graphs.json").read_text()))
        self.assertEqual(len(ctx.sim.requests), 504)
        self.assertTrue((folder / "report.html").is_file())
