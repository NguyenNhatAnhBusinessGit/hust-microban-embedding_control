"""Desktop physics integration and dependency isolation. All servo I/O is virtual."""

from __future__ import annotations

import hashlib
import io
import json
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stdout
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from microban_control import STS3215, V1_RIGHT_KNEE, CommandRejected, ServoBus, ServoConfig
from microban_sim import DriveSample, MuJoCoTransport, open_interface, setup_mujoco

from CoreService import RobotRuntime
from Workspace.Init.mujoco_bench import mujoco_bench

KNEE = "R_J4_Knee_Pitch"
ANKLE = "L_J6_Ankle_Roll"
V1 = Path(__file__).resolve().parents[1] / "Libraries/microban_sim/mujoco/v1/assembled.xml"


class IsolationTests(unittest.TestCase):
    def test_v1_bundle_is_complete_without_an_external_checkout(self) -> None:
        scene = ET.parse(V1)
        compiler = scene.find("compiler")
        assert compiler is not None
        self.assertEqual(compiler.get("meshdir"), ".")
        files = {node.attrib["file"] for node in scene.findall(".//*[@file]")}
        self.assertEqual(len(files), 24)
        hashes = json.loads((V1.parent / "manifest.json").read_text())["sha256"]
        self.assertEqual(set(hashes), files | {V1.name})
        for name, expected in hashes.items():
            with self.subTest(asset=name):
                path = (V1.parent / name).resolve()
                self.assertTrue(path.is_relative_to(V1.parent))
                self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), expected)

    def test_interface_returns_child_without_waiting(self) -> None:
        root = Path(__file__).resolve().parents[1]
        with patch("microban_sim.launcher.subprocess.Popen") as spawn:
            child = open_interface(workspace=root, seconds=12)
            self.assertIs(child, spawn.return_value)
            spawn.assert_called_once_with(
                [sys.executable, "-u", "main.py", "--viewer", "--seconds", "12"], cwd=root
            )
            spawn.return_value.wait.assert_not_called()

    def test_default_workspace_never_imports_desktop_backend(self) -> None:
        script = """
import sys, tempfile
from pathlib import Path
from CoreService import RobotRuntime
runtime = RobotRuntime()
runtime.load_init("Workspace.Init")
runtime.load_systems("Workspace.Systems")
with tempfile.TemporaryDirectory() as folder:
    runtime.start(seconds=0.02,root=Path(folder))
assert not {"mujoco","microban_sim","numpy"}.intersection(sys.modules)
"""
        subprocess.run([sys.executable, "-c", script], check=True, capture_output=True)

    def test_missing_dependency_has_install_hint(self) -> None:
        script = """
import sys
sys.modules["mujoco"] = None
from microban_sim import setup_mujoco
try:
    setup_mujoco()
except ImportError as exc:
    assert ".[mujoco]" in str(exc)
else:
    raise AssertionError("Expected a missing optional dependency")
"""
        subprocess.run([sys.executable, "-c", script], check=True, capture_output=True)


@unittest.skipUnless(find_spec("mujoco"), "Install the mujoco extra for desktop physics")
class SimulationTests(unittest.TestCase):
    def test_long_bench_step_preserves_error_and_default_policy(self) -> None:
        runtime = RobotRuntime()
        runtime.load_systems("Workspace.Systems")
        with TemporaryDirectory() as tmp, mujoco_bench(runtime), redirect_stdout(io.StringIO()):
            folder = runtime.start(seconds=3, root=Path(tmp))
            stats = json.loads((folder / "summary.json").read_text())["motors"]["knee"]
            self.assertEqual(stats["faulted_samples"], 0)
            self.assertGreater(abs(stats["final_error_deg"]), 0.5)
            self.assertLess(abs(stats["final_error_deg"]), 1)
            self.assertEqual(V1_RIGHT_KNEE.tolerance_deg, 0.5)

    def test_supported_v1_contacts_and_pose(self) -> None:
        runtime = RobotRuntime()
        runtime.load_systems("Workspace.Systems")
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            with mujoco_bench(runtime, supported_v1=True) as sim:
                self.assertEqual(sim.get_model().nu, 12)
                self.assertEqual(sim.get_model().nmesh, 34)
                self.assertEqual(sim.get_data().ncon, 0)
                folder = runtime.start(seconds=3, root=Path(tmp))
                self.assertAlmostEqual(sim.position_deg(KNEE), 30, delta=1)
                self.assertAlmostEqual(sim.position_deg(ANKLE), 10, delta=1)
                self.assertEqual(sim.get_data().ncon, 0)
            info = json.loads((folder / "mujoco.json").read_text())
            self.assertEqual(len(info["held_at_zero_deg"]), 10)
            self.assertEqual(info["supported_v1"], True)
            self.assertEqual(info["xml_sha256"], hashlib.sha256(V1.read_bytes()).hexdigest())
        with setup_mujoco(V1) as original:
            self.assertEqual(original.get_model().nq, 19)

    def test_named_hinges_and_independent_sessions(self) -> None:
        a, b = setup_mujoco(), setup_mujoco()
        self.addCleanup(b.close)
        self.addCleanup(a.close)
        self.assertEqual(a.get_model().nu, 2)
        self.assertIsNot(a.get_data(), b.get_data())
        samples: list[DriveSample] = []
        a.stepped.connect(samples.append)
        a.set_target_deg(KNEE, 15)
        a.step(0.02)
        self.assertGreater(a.position_deg(KNEE), 0)
        self.assertEqual(b.now(), 0)
        self.assertEqual(b.position_deg(KNEE), 0)
        self.assertAlmostEqual(a.now(), 0.02)
        self.assertEqual(samples[0].target_deg, 15)
        self.assertEqual(samples[0].target_since_s, 0)
        self.assertGreater(samples[0].clipped_ms, 0)
        self.assertLessEqual(abs(samples[0].torque_nm), 0.980665)
        self.assertEqual(len(samples), 1)
        a.stop(KNEE)
        self.assertEqual(a.get_data().ctrl[0], 0)
        a.step()
        self.assertIsNone(samples[-1].target_deg)
        a.close()
        self.assertTrue(a.stepped.destroyed)
        with self.assertRaises(RuntimeError):
            a.step()

    def test_invalid_inputs_do_not_advance_time(self) -> None:
        sim = setup_mujoco()
        self.addCleanup(sim.close)
        with self.assertRaises(ValueError):
            sim.set_target_deg("unknown", 0)
        for value in (-1, 80, float("nan")):
            with self.assertRaises(ValueError):
                sim.set_target_deg(KNEE, value)
        for seconds in (0, -0.01, 0.00075):
            with self.assertRaises(ValueError):
                sim.step(seconds)
        self.assertEqual(sim.now(), 0)
        with self.assertRaises(ValueError):
            setup_mujoco(delay_ms=-1)

    def test_custom_mjcf_resolves_actuator_by_joint_not_index(self) -> None:
        xml = """<mujoco><worldbody>
        <body><joint name="a"/><geom type="sphere" size=".1"/></body>
        <body pos="1 0 0"><joint name="b"/><geom type="sphere" size=".1"/></body>
        </worldbody><actuator><motor joint="b"/><motor joint="a" ctrlrange="-.1 .1" ctrllimited="true"/>
        </actuator></mujoco>"""
        with TemporaryDirectory() as folder:
            path = Path(folder) / "custom.xml"
            path.write_text(xml)
            sim = setup_mujoco(model=path)
            self.addCleanup(sim.close)
            sim.set_target_deg("a", 12)
            sim.step()
            self.assertEqual(sim.get_data().ctrl[0], 0)
            self.assertAlmostEqual(sim.get_data().ctrl[1], 0.1)
            self.assertGreater(sim.position_deg("a"), 0)
            self.assertEqual(sim.position_deg("b"), 0)
            path.write_text(xml.replace('<motor joint="b"', '<position joint="b"'))
            other = setup_mujoco(path)
            self.addCleanup(other.close)
            with self.assertRaisesRegex(ValueError, "torque motor"):
                other.set_target_deg("b", 10)

    def test_sync_requires_acknowledgement_and_clears_delayed_goals(self) -> None:
        sim = setup_mujoco(delay_ms=20)
        self.addCleanup(sim.close)
        bridge = MuJoCoTransport(sim, (7,))
        self.addCleanup(bridge.close)
        motor = STS3215(ServoBus(bridge), ServoConfig(7, profile=V1_RIGHT_KNEE), clock=sim.now)
        self.addCleanup(motor.close)
        with self.assertRaises(RuntimeError):
            bridge.advance(0.01)
        bridge.sync_servo(motor)
        with self.assertRaises(ValueError):
            bridge.sync_servo(motor)
        with self.assertRaises(CommandRejected):
            motor.move_to_position(-10)
        self.assertIsNone(motor.last_command)
        motor.move_to_position(15)
        bridge.advance(0.01)
        motor.stop()
        bridge.advance(0.03)
        self.assertEqual(sim.get_data().ctrl[0], 0)
        motor.commanded.disconnect_all()
        motor.move_to_position(20)
        with self.assertRaisesRegex(RuntimeError, "disagree"):
            bridge.advance(0.01)
        self.assertAlmostEqual(sim.now(), 0.04)
        bridge.close()
        self.assertEqual(motor.stopped.listener_count, 0)

    def test_workspace_timing_feedback_clipping_and_no_extra_reads(self) -> None:
        with TemporaryDirectory() as tmp:
            runtime = RobotRuntime()
            runtime.load_systems("Workspace.Systems")
            requests: list[bytes] = []
            runtime.on_shutdown.connect(lambda ctx: requests.extend(ctx.sim.requests))
            with mujoco_bench(runtime, delay_ms=20), redirect_stdout(io.StringIO()):
                folder = runtime.start(seconds=1, root=Path(tmp))
            metadata = json.loads((folder / "mujoco.json").read_text())
            summary = json.loads((folder / "summary.json").read_text())["motors"]
            graphs = json.loads((folder / "graphs.json").read_text(encoding="utf-8"))
            traces = {g["name"]: g["series"] for g in graphs}
            self.assertEqual(len(requests), 2 * (101 + 50 + 1))
            for name, joint in (("knee", KNEE), ("ankle", ANKLE)):
                self.assertEqual(summary[name]["samples"], 101)
                self.assertEqual(summary[name]["events"]["commanded"], 50)
                self.assertLess(abs(summary[name]["final_error_deg"]), 1)
                self.assertAlmostEqual(metadata["joints"][joint]["first_clip_s"], 0.02)
                applied = traces["Target after delay"][joint]
                self.assertAlmostEqual(next(t for t, v in applied if abs(v) > 1), 0.02)
                clipped = traces["Time clipped in preceding tick"][joint]
                self.assertAlmostEqual(
                    sum(v for _, v in clipped) / 1000, metadata["joints"][joint]["clipped_s"]
                )
            self.assertGreater(max(v for _, v in traces["Joint speed"]["ankle"]), 0)
            self.assertAlmostEqual(metadata["elapsed_s"], 1)

    def test_failed_control_discards_targets_and_saves_partial_run(self) -> None:
        rt = RobotRuntime()
        with TemporaryDirectory() as tmp:
            with (
                self.assertRaisesRegex(RuntimeError, "injected"),
                redirect_stdout(io.StringIO()),
                mujoco_bench(rt),
            ):

                def reject(dt: float) -> None:
                    raise RuntimeError("injected")

                rt.load_systems("Workspace.Systems")
                rt.connect_control(reject, priority=10)
                rt.start(seconds=0.03, root=Path(tmp))
            folder = next(Path(tmp).iterdir())
            info = json.loads((folder / "mujoco.json").read_text())
            self.assertEqual(info["elapsed_s"], 0)
            summary = json.loads((folder / "summary.json").read_text())
            self.assertEqual(summary["status"], "interrupted")
            for motor in summary["motors"].values():
                self.assertNotIn("commanded", motor["events"])
                self.assertEqual(motor["events"]["stopped"], 1)
