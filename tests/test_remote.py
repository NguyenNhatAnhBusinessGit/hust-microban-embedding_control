"""Live updates, the upload tool and cable timing. No Pi, network or port is used."""

import io
import json
import shutil
import subprocess
import sys
import tarfile
import unittest
from contextlib import redirect_stdout
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any
from unittest import mock
from urllib.parse import quote
from urllib.request import urlopen

from microban_control import Graphs, LiveDashboard, ServoBus, ServoPort, record_run
from microban_control.dashboard import _encode

from CoreService import RobotRuntime
from tests.test_port import Cable, plugged
from tools import run_on_pi, time_servos
from Workspace.Init.robot import build

ROOT = Path(__file__).resolve().parents[1]


class Temp(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)


class LiveUpdateTests(Temp):
    def test_viewers_get_every_point_once(self) -> None:
        ctx, graphs = build(), Graphs()
        self.addCleanup(graphs.close)
        graph = graphs.create_graph("Ticks")
        graph.plot(ctx.knee.sampled, lambda r: r.position_ticks)

        def tick(count: int) -> None:
            for _ in range(count):
                ctx.knee.poll()
                ctx.sim.advance(0.01)

        with LiveDashboard() as live:

            def get(after: str | None = None) -> dict[str, Any]:
                query = "" if after is None else "?after=" + quote(after)
                with urlopen(live.url + "data" + query, timeout=2) as response:
                    data: dict[str, Any] = json.load(response)
                return data

            with record_run(ctx.knee, root=self.root, graphs=graphs, live=live):
                tick(10)
                first = get()
                self.assertFalse(first["added"])
                tick(3)
                late = graphs.create_graph("Late")
                late.add_value(0.1, 1)
                second = get(first["mark"])
                self.assertTrue(second["added"])
                self.assertEqual(
                    [round(r["time_s"], 2) for r in second["samples"]], [0.1, 0.11, 0.12]
                )
                self.assertEqual(
                    [len(g["series"]["Value"]) for g in second["graphs"]],
                    [3, 1],
                )
                # A lost answer is asked for again. Another viewer is not affected.
                self.assertEqual(get(first["mark"])["samples"], second["samples"])
                self.assertEqual(get(second["mark"])["samples"], [])
                self.assertEqual(len(get()["samples"]), 13)
                self.assertFalse(get("unknown")["added"])
                # Too far behind: the recent window again, not everything.
                tick(600)
                behind = get(second["mark"])
                self.assertFalse(behind["added"])
                self.assertEqual(len(behind["samples"]), 500)
            self.assertEqual(len(get(behind["mark"])["samples"]), 613)

    def test_browser_merge_keeps_the_window_and_the_paused_view(self) -> None:
        node = shutil.which("node")
        if node is None:
            self.skipTest("Needs Node.js")
        page = (ROOT / "Libraries/microban_control/report.html").read_text(encoding="utf-8")
        start = page.index("function merge(")
        script = (
            page[start : page.index("let failures", start)]
            + """
const row=(d,t,e)=>({device:d,time_s:t,error_deg:e});
const msg=(added,samples,points)=>({added,window:3,samples,
  graphs:[{name:"g",series:{a:points}}],summary:{motors:{k:{events:{}},h:{events:{}}}}});
const a=merge(null,msg(false,[row("k",1,3),row("k",2,-4),row("h",2,null)],[[1,1],[2,2]]));
const before=JSON.stringify(a);
const b=merge(a,msg(true,[row("k",3,0),row("k",4,1),row("h",3,2)],[[3,3],[4,4]]));
console.log(JSON.stringify({same:before===JSON.stringify(a),rmse:a.summary.motors.k.rmse_deg,
  none:a.summary.motors.h.rmse_deg,k:b.samples.filter(r=>r.device==="k").map(r=>r.time_s),
  median:b.summary.motors.k.median_abs_error_deg,peak:b.summary.motors.k.peak_abs_error_deg,
  points:b.graphs[0].series.a}));
"""
        )
        done = subprocess.run([node, "-e", script], capture_output=True, text=True, check=True)
        self.assertEqual(
            json.loads(done.stdout),
            {
                "same": True,
                "rmse": (12.5) ** 0.5,
                "none": None,
                "k": [2, 3, 4],
                "median": 1,
                "peak": 4,
                "points": [[2, 2], [3, 3], [4, 4]],
            },
        )

    def test_pieces_are_the_same_json(self) -> None:
        cases: list[object] = [
            {},
            [],
            {"a": list(range(101)), 'q"': {"b": [], "c": None}, "é": [1.5, "x"]},
            [{"n": i} for i in range(50)],
            [(i, i / 2) for i in range(51)],
        ]
        for case in cases:
            with self.subTest(case=str(case)[:30]):
                self.assertEqual(json.loads("".join(_encode(case))), json.loads(json.dumps(case)))
        with self.assertRaises(ValueError):
            "".join(_encode({"a": float("nan")}))

    def test_other_threads_take_short_turns_only_in_a_paced_run(self) -> None:
        normal = sys.getswitchinterval()
        for paced in (True, False):
            seen: list[float] = []
            runtime = RobotRuntime()
            runtime.load_init(build)
            runtime.connect_control(
                lambda dt, seen=seen: seen.append(sys.getswitchinterval())  # type: ignore[misc]
            )
            runtime.start(0.02, root=self.root, paced=paced)
            self.assertAlmostEqual(seen[0], 0.0005 if paced else normal)
            self.assertAlmostEqual(sys.getswitchinterval(), normal)


class UploadTests(Temp):
    def policy(self) -> Path:
        folder = self.root / "walk_1"
        folder.mkdir()
        (folder / "policy.yaml").write_text("a: 1", encoding="utf-8")
        (folder / "policy.onnx").write_bytes(b"network")
        (folder / "notes.txt").write_text("private", encoding="utf-8")
        return folder

    def test_pack_takes_policy_files_and_names_the_content(self) -> None:
        folder = self.policy()
        key, data = run_on_pi.pack(folder)
        with tarfile.open(fileobj=io.BytesIO(data)) as tar:
            self.assertEqual(tar.getnames(), ["walk_1/policy.onnx", "walk_1/policy.yaml"])
        self.assertEqual(run_on_pi.pack(folder)[0], key)
        (folder / "policy.onnx").write_bytes(b"changed")
        self.assertNotEqual(run_on_pi.pack(folder)[0], key)

    def test_unsafe_names_are_refused(self) -> None:
        for name in ("a b", "x;reboot", "$(id)"):
            folder = self.root / name
            folder.mkdir()
            with self.subTest(name), self.assertRaisesRegex(run_on_pi.PiError, "Rename"):
                run_on_pi.pack(folder)
        for host in ("-oProxyCommand=x", "pi;id", ""):
            with self.subTest(host=host), self.assertRaisesRegex(run_on_pi.PiError, "host"):
                run_on_pi.Pi(host)

    def archive(self, *names: str, link: bool = False) -> bytes:
        buffer = io.BytesIO()
        with tarfile.open(fileobj=buffer, mode="w:gz") as tar:
            for name in names:
                info = tarfile.TarInfo(name)
                if link:
                    info.type, info.linkname = tarfile.SYMTYPE, "/etc/passwd"
                tar.addfile(info, io.BytesIO())
        return buffer.getvalue()

    def test_report_stays_inside_its_own_folder(self) -> None:
        folder = run_on_pi.unpack(self.archive("run1/report.html"), self.root)
        self.assertEqual(folder, self.root / "pi-run1")
        self.assertTrue((folder / "report.html").is_file())
        for data in (
            self.archive("run2/../../evil"),
            self.archive("../evil"),
            self.archive("/evil"),
            self.archive("run2/a", "run3/a"),
            self.archive("run2/a", link=True),
        ):
            with self.assertRaises(run_on_pi.PiError):
                run_on_pi.unpack(data, self.root)
        self.assertEqual([p.name for p in self.root.iterdir()], ["pi-run1"])
        with self.assertRaises(FileExistsError):
            run_on_pi.unpack(self.archive("run1/report.html"), self.root)

    def test_a_different_version_or_missing_pi_stops_before_upload(self) -> None:
        pi = run_on_pi.Pi("fake")
        with (
            mock.patch.object(pi, "run", return_value=b"0" * 40),
            self.assertRaisesRegex(run_on_pi.PiError, "--update"),
        ):
            run_on_pi.check_version(pi, False)
        gone = subprocess.CompletedProcess([], 255, b"", b"timed out")
        with (
            mock.patch("tools.run_on_pi.subprocess.run", return_value=gone),
            self.assertRaisesRegex(run_on_pi.PiError, "Check that it is on"),
        ):
            pi.run("true")

    @unittest.skipUnless(find_spec("onnxruntime") and find_spec("yaml"), "Needs the policy extra")
    def test_a_bad_policy_never_reaches_the_pi(self) -> None:
        out = io.StringIO()
        with mock.patch.object(run_on_pi, "Pi") as pi, redirect_stdout(out):
            self.assertEqual(run_on_pi.main(["--policy", str(self.policy())]), 1)
        pi.assert_not_called()
        run_on_pi.check_policy(ROOT / "policies" / "dummy_v1")


class CableTimingTests(unittest.TestCase):
    def test_it_only_reads(self) -> None:
        cable, out = Cable(24, 25), io.StringIO()
        with plugged(cable), redirect_stdout(out):
            self.assertEqual(time_servos.main(["--port", "fake", "--count", "50"]), 0)
        self.assertEqual(cable.writes, [])
        self.assertIn("Reading servo 24, 25", out.getvalue())
        self.assertIn("No answer: 0 of 50", out.getvalue())

    def test_times_and_lost_answers(self) -> None:
        cable, now = Cable(24), 0.0

        def clock() -> float:
            nonlocal now
            now += 0.0004
            return now

        with plugged(cable), ServoPort("fake") as port:
            spent, lost = time_servos.measure(ServoBus(port), [24, 25], 10, clock)
        self.assertEqual((len(spent), lost), (5, 5))
        self.assertAlmostEqual(spent[0], 0.4)
        for ms, words in ((0.2, ("fits", "fits")), (0.6, ("is tight", "does not fit"))):
            out = io.StringIO()
            with redirect_stdout(out):
                time_servos.show([ms] * 10, 0, 100)
            lines = out.getvalue().splitlines()[-2:]
            for line, word in zip(lines, words, strict=True):
                self.assertIn(f"It {word} in the 10 ms tick", line)

    def test_silence_and_a_missing_port_fail(self) -> None:
        cable, out = Cable(), io.StringIO()
        cable.mute = True
        with plugged(cable), redirect_stdout(out):
            self.assertEqual(time_servos.main(["--port", "fake"]), 1)
        with (
            mock.patch("microban_control.port.open_serial", side_effect=OSError("missing")),
            redirect_stdout(out),
        ):
            self.assertEqual(time_servos.main(["--port", "fake"]), 1)


if __name__ == "__main__":
    unittest.main()
