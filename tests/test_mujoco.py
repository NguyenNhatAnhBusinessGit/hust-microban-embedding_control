"""Desktop physics integration and dependency isolation. All servo I/O is virtual."""

from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import shutil
import struct
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stdout
from dataclasses import replace
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING
from unittest.mock import patch

from assemblies import JOINT_NAMES, BipedalRigidBody, BipedConfig
from equations import CalibrationProfile
from microban_control import (
    STS3215,
    V1_RIGHT_KNEE,
    CommandRejected,
    ServoBus,
    ServoConfig,
    load_run,
)
from microban_sim import (
    DriveSample,
    MuJoCoSimulation,
    MuJoCoTransport,
    open_interface,
    setup_mujoco,
)
from microban_sim.mujoco import loading
from microban_sim.mujoco.loading import load_model, load_spec

from CoreService import RobotContext, RobotRuntime
from Workspace.Init.mujoco_bench import DEFAULT_BIPED, mujoco_bench

if TYPE_CHECKING:
    import mujoco as mj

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


@unittest.skipUnless(find_spec("mujoco"), "Install the mujoco extra for desktop physics")
class AnyFolderTests(unittest.TestCase):
    """MuJoCo on Windows cannot open these paths by itself."""

    FOLDER = "Đồ án robot 机器人"

    def setUp(self) -> None:
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    @staticmethod
    def mesh(path: Path, half_m: float) -> None:
        """A small closed STL. Its mass grows with the cube of its size."""
        a, b, c = (-half_m, -half_m, -half_m), (half_m, -half_m, -half_m), (0, half_m, -half_m)
        d = (0, 0, half_m)
        faces = ((a, c, b), (a, b, d), (b, c, d), (c, a, d))
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(
            bytes(80)
            + struct.pack("<I", len(faces))
            + b"".join(struct.pack("<12fH", 0, 0, 0, *p, *q, *r, 0) for p, q, r in faces)
        )

    def model(self, folder: Path, *meshes: str, head: str = "") -> Path:
        assets = "".join(f'<mesh name="m{i}" file="{file}"/>' for i, file in enumerate(meshes))
        bodies = "".join(
            f'<body><freejoint/><geom type="mesh" mesh="m{i}"/></body>' for i in range(len(meshes))
        )
        path = folder / "mô hình.xml"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            f"<mujoco>{head}<asset>{assets}</asset><worldbody>{bodies}</worldbody></mujoco>",
            encoding="utf-8",
        )
        return path

    def test_v1_is_the_same_model_from_an_accented_folder(self) -> None:
        import mujoco as mj
        import numpy as np

        copy = self.root / self.FOLDER / "v1"
        shutil.copytree(V1.parent, copy)

        def content(model: mj.MjModel) -> bytes:
            data = np.empty(mj.mj_sizeModel(model), np.uint8)
            mj.mj_saveModel(model, None, data)
            return data.tobytes()

        for free in (False, True):
            with (
                self.subTest(free=free),
                setup_mujoco(supported_v1=not free, free_v1=free) as bundled,
                setup_mujoco(copy / V1.name, supported_v1=not free, free_v1=free) as moved,
            ):
                self.assertTrue(content(bundled.get_model()) == content(moved.get_model()))
                for sim in (bundled, moved):
                    sim.set_target_deg("R_J4_Knee_Pitch", 20)
                    sim.step(0.1)
                np.testing.assert_array_equal(bundled.get_data().qpos, moved.get_data().qpos)

    def test_custom_model_finds_every_kind_of_reference(self) -> None:
        folder = self.root / self.FOLDER
        self.mesh(folder / "lưới/khớp.stl", 0.1)
        self.mesh(folder / "chung/Plain.stl", 0.05)
        self.mesh(folder / "lưới/Extra.stl", 0.1)
        # A decoy outside meshdir. MuJoCo looks in meshdir first.
        self.mesh(folder / "khớp.stl", 0.2)
        (folder / "phần").mkdir()
        (folder / "phần/Settings.xml").write_text(
            '<mujoco><compiler meshdir="lưới"/>'
            '<asset><mesh name="extra" file="Extra.stl"/></asset></mujoco>',
            encoding="utf-8",
        )
        path = self.model(
            folder, "khớp.stl", "../chung/Plain.stl", head='<include file="phần/Settings.xml"/>'
        )
        for name, model in (
            ("model", load_model(path)),
            ("spec", load_spec(path).compile()),
        ):
            with self.subTest(name):
                big, small = model.body_mass[1:]
                self.assertAlmostEqual(big / small, 8, places=4)
                self.assertEqual(model.nmesh, 3)
        with setup_mujoco(path) as sim:
            self.assertEqual(sim.summary()["model"], path.name)

    def test_same_file_name_in_two_folders(self) -> None:
        names = ("Vis/Part.stl", "Col/Part.stl")
        folder = self.root / self.FOLDER
        for name, half_m in zip(names, (0.1, 0.05), strict=True):
            self.mesh(folder / name, half_m)
        big, small = load_model(self.model(folder, *names)).body_mass[1:]
        self.assertAlmostEqual(big / small, 8, places=4)

    def test_plain_folder_keeps_the_native_loader(self) -> None:
        if not str(self.root).isascii():
            self.skipTest("The temporary folder has special letters")
        folder = self.root / "plain"
        self.mesh(folder / "part.stl", 0.1)
        path = self.model(folder, "part.stl").rename(folder / "model.xml")
        with patch.object(loading, "load_spec", side_effect=AssertionError("Read in memory")):
            self.assertEqual(load_model(path).nmesh, 1)

    def test_accented_name_of_an_included_model_is_explained(self) -> None:
        folder = self.root / self.FOLDER
        path = self.model(folder, head='<include file="cài đặt.xml"/>')
        (folder / "cài đặt.xml").write_text("<mujoco/>", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Rename that file"):
            load_spec(path)

    def test_missing_file_is_named_in_the_error(self) -> None:
        path = self.model(self.root / self.FOLDER, "not here.stl")
        with self.assertRaisesRegex(ValueError, "not here.stl"):
            load_model(path)


@unittest.skipUnless(find_spec("mujoco"), "Install the mujoco extra for desktop physics")
class BipedTests(unittest.TestCase):
    """Twelve calibrated joints on supported V1, through the same servos and bridge."""

    def setUp(self) -> None:
        self.config = BipedConfig.load(DEFAULT_BIPED)

    def assemble(
        self, config: BipedConfig
    ) -> tuple[MuJoCoSimulation, MuJoCoTransport, BipedalRigidBody]:
        sim = setup_mujoco(supported_v1=True)
        self.addCleanup(sim.close)
        bridge = MuJoCoTransport(sim, tuple(c.servo_id for c in config.servos))
        self.addCleanup(bridge.close)
        body = BipedalRigidBody(config, ServoBus(bridge), clock=sim.now, inertia=sim.body_inertia)
        for motor in body.motors:
            self.addCleanup(motor.close)
            bridge.sync_servo(motor)
        return sim, bridge, body

    def test_joint_loss_and_range_come_from_its_own_profile(self) -> None:
        knee = CalibrationProfile(damping_nm_s_rad=0.2, friction_nm=0.07)
        sim, bridge, body = self.assemble(self.config.with_calibration(KNEE, knee))
        model = sim.get_model()
        for name in JOINT_NAMES:
            with self.subTest(joint=name):
                expected = knee if name == KNEE else CalibrationProfile()
                dof = int(model.joint(name).dofadr[0])
                self.assertEqual(body.joints[name].calibration, expected)
                self.assertEqual(sim.calibration(name), expected)
                self.assertEqual(model.dof_damping[dof], expected.damping_nm_s_rad)
                self.assertEqual(model.dof_frictionloss[dof], expected.friction_nm)
                lo, hi = sim.joint_limits_deg(name)
                self.assertAlmostEqual(body.joints[name].limits.min_deg, lo)
                self.assertAlmostEqual(body.joints[name].limits.max_deg, hi)
        with self.assertRaisesRegex(ValueError, "Conflicting calibration"):
            sim.register_joint(KNEE, CalibrationProfile())
        with setup_mujoco() as bench:
            transport = MuJoCoTransport(bench, (1,))
            motor = STS3215(ServoBus(transport), ServoConfig(1), clock=bench.now)
            self.addCleanup(motor.close)
            with self.assertRaisesRegex(ValueError, "exceed model limits"):
                transport.sync_servo(motor, KNEE)

    def test_reversal_inside_the_play_leaves_the_joint_still(self) -> None:
        def reverse(backlash_deg: float) -> list[DriveSample]:
            profile = replace(self.config.calibrations[KNEE], backlash_deg=backlash_deg)
            sim, bridge, body = self.assemble(self.config.with_calibration(KNEE, profile))
            knee: list[DriveSample] = []
            sim.stepped.connect(lambda s: knee.append(s) if s.joint == KNEE else None)
            ends = []
            for goal in (20, 19, 15):
                body.home()
                body.right.knee.flex(goal)
                for _ in range(10):
                    bridge.advance(0.1)
                    for motor in body.motors:
                        motor.poll()
                ends.append(knee[-1])
            return ends

        up, inside, past = reverse(2)
        # Servo targets are quantized to 360/4096 degrees before the drive sees them.
        for sample, expected in ((up, 19), (inside, 19), (past, 16)):
            self.assertIsNotNone(sample.effective_target_deg)
            self.assertAlmostEqual(sample.effective_target_deg or 0, expected, delta=0.05)
        self.assertAlmostEqual(inside.position_deg, up.position_deg, delta=0.01)
        self.assertLess(past.position_deg, inside.position_deg - 2)
        ideal_up, ideal_inside, _ = reverse(0)
        self.assertLess(ideal_inside.position_deg, ideal_up.position_deg - 0.5)

    def test_stop_discards_commands_waiting_in_the_delay_line(self) -> None:
        sim, bridge, body = self.assemble(self.config.with_overrides(delay_ms=30))
        last: dict[str, DriveSample] = {}
        sim.stepped.connect(lambda s: last.__setitem__(s.joint, s))
        body.home()
        body.right.knee.flex(40)
        bridge.advance(0.02)
        encoder = body.right.knee.pitch.config.encoder
        self.assertEqual(last[KNEE].command_deg, encoder.angle(encoder.ticks(40)))
        self.assertAlmostEqual(last[KNEE].target_deg or 0, 0, delta=0.05)
        for motor in body.motors:
            motor.stop()
        bridge.advance(0.05)
        self.assertFalse(sim.get_data().ctrl.any())
        self.assertIsNone(last[KNEE].target_deg)
        for motor in body.motors:
            motor.poll()
        # A restart begins at the observed pose. The cancelled 40 degrees must not resurface.
        resting = sim.position_deg(KNEE)
        body.home()
        bridge.advance(0.02)
        self.assertAlmostEqual(last[KNEE].target_deg or 0, resting, delta=0.05)
        bridge.advance(0.02)
        self.assertEqual(last[KNEE].target_deg, 0)

    def test_one_axis_past_its_limit_cancels_the_whole_tick(self) -> None:
        runtime = RobotRuntime()
        runtime.load_systems("Workspace.Systems")
        robots: list[RobotContext] = []
        runtime.on_ready.once(robots.append)

        def overreach(dt_s: float) -> None:
            body = robots[0].body
            assert body is not None
            body.left.ankle.set_pose(pitch_deg=0, roll_deg=30)

        runtime.connect_control(overreach, priority=10)
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            with (
                self.assertRaisesRegex(CommandRejected, "Outside"),
                mujoco_bench(runtime, biped=self.config),
            ):
                runtime.start(seconds=0.1, root=Path(tmp))
            folder = next(Path(tmp).iterdir())
            motors = json.loads((folder / "summary.json").read_text())["motors"]
            self.assertEqual(json.loads((folder / "mujoco.json").read_text())["elapsed_s"], 0)
        self.assertEqual(tuple(motors), JOINT_NAMES)
        for name, motor in motors.items():
            with self.subTest(joint=name):
                self.assertNotIn("commanded", motor["events"])
                self.assertEqual(motor["events"]["stopped"], 1)

    def test_workspace_drives_all_joints_with_latency_and_backlash(self) -> None:
        runtime = RobotRuntime()
        runtime.load_systems("Workspace.Systems")
        config = self.config.with_overrides(delay_ms=15, backlash_deg=0.8)
        with TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            with mujoco_bench(runtime, biped=config) as sim:
                folder = runtime.start(seconds=1, root=Path(tmp))
                self.assertEqual(sim.get_data().ncon, 0)
            info = json.loads((folder / "mujoco.json").read_text())
            motors = json.loads((folder / "summary.json").read_text())["motors"]
            with (folder / "drives.csv").open(encoding="utf-8", newline="") as trace:
                rows = list(csv.DictReader(trace))
            saved = load_run(folder)
        self.assertEqual((saved.source, saved.status), ("simulation", "complete"))
        self.assertEqual(tuple(saved.samples), JOINT_NAMES)
        self.assertEqual({len(s) for s in saved.samples.values()}, {101})
        self.assertEqual({len(c) for c in saved.commands.values()}, {50})
        self.assertTrue(info["biped"])
        self.assertEqual(info["held_at_zero_deg"], [])
        self.assertAlmostEqual(info["final_body"]["mass_kg"], 1.92116, places=5)
        self.assertEqual(set(info["joints"]), set(JOINT_NAMES))
        self.assertEqual(len(rows), 12 * 100)
        for name in JOINT_NAMES:
            with self.subTest(joint=name):
                self.assertEqual(info["joints"][name]["effective_delay_ms"], 15)
                self.assertEqual(info["joints"][name]["calibration"]["backlash_deg"], 0.8)
                self.assertEqual(motors[name]["events"]["commanded"], 50)
                self.assertEqual(motors[name]["faulted_samples"], 0)
                joint = [row for row in rows if row["joint"] == name]
                slack = [
                    abs(float(r["effective_target_deg"]) - float(r["target_deg"])) for r in joint
                ]
                self.assertAlmostEqual(max(slack), 0.4)
                self.assertTrue(all(abs(float(r["torque_nm"])) <= 0.980665 for r in joint))
        with (
            self.assertRaisesRegex(ValueError, "not twice"),
            mujoco_bench(RobotRuntime(), biped=config, delay_ms=5),
        ):
            pass

    def test_body_inertia_matches_the_free_model_mass_matrix(self) -> None:
        import mujoco as mj
        import numpy as np

        sim, _, body = self.assemble(self.config)
        free = load_model(V1)
        data = mj.MjData(free)
        for name, limits in ((n, m.limits) for n, m in body.joints.items()):
            angle = math.radians(limits.min_deg * 0.3 + limits.max_deg * 0.6)
            sim.get_data().qpos[sim.get_model().joint(name).qposadr[0]] = angle
            data.qpos[free.joint(name).qposadr[0]] = angle
        mj.mj_forward(free, data)
        mass = np.zeros((free.nv, free.nv))
        mj.mj_fullM(free, mass, data.qM)
        state = body.inertial_state()
        self.assertAlmostEqual(state.mass_kg, mass[0, 0])
        com = np.array(state.com_m) - sim.get_model().body("Pelvis").pos
        # Shift the central tensor to the pelvis origin, where MuJoCo expresses it.
        shifted = np.array(state.inertia_kg_m2) + state.mass_kg * (
            (com @ com) * np.eye(3) - np.outer(com, com)
        )
        np.testing.assert_allclose(shifted, mass[3:6, 3:6], atol=1e-12)
