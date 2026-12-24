"""Simulated IMU, standing start and replay of saved runs. All motion is simulated."""

from __future__ import annotations

import csv
import hashlib
import io
import json
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import TYPE_CHECKING, TypeVar
from unittest.mock import patch

from assemblies import JOINT_NAMES, BipedConfig
from equations import CalibrationProfile
from microban_control import (
    STS3215,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    Event,
    Record,
    RecordedRun,
    ServoBus,
    ServoConfig,
    load_run,
    record_run,
)
from microban_sim import (
    MuJoCoSimulation,
    MuJoCoTransport,
    recorded_calibrations,
    replay_run,
    setup_mujoco,
)
from microban_sim.mujoco.loading import load_spec

from CoreService import RobotRuntime
from tools.replay import main as replay_command
from Workspace.Init.mujoco_bench import DEFAULT_BIPED, mujoco_bench

if TYPE_CHECKING:
    import mujoco as mj

R = TypeVar("R", bound=Record)
KNEE = "R_J4_Knee_Pitch"
V1 = Path(__file__).resolve().parents[1] / "Libraries/microban_sim/mujoco/v1/assembled.xml"
HAS_MUJOCO = find_spec("mujoco") is not None


def crouch(bend: float) -> dict[str, float]:
    """Both feet stay parallel to the pelvis."""
    angles = (0.0, 0.0, -bend / 2, bend, -bend / 2, 0.0)
    return dict(zip(JOINT_NAMES, angles * 2, strict=True))


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo dependency")
class IMUTests(unittest.TestCase):
    def sim(self, **options: bool) -> MuJoCoSimulation:
        sim = setup_mujoco(**options)  # type: ignore[arg-type]
        self.addCleanup(sim.close)
        return sim

    def test_level_and_still_reads_gravity_upwards(self) -> None:
        sim = self.sim(supported_v1=True)
        sim.step(0.01)
        accel, gyro = sim.read_imu()
        for value, expected in zip((*accel, *gyro), (0, 0, 9.80665, 0, 0, 0), strict=True):
            self.assertAlmostEqual(value, expected, places=9)

    def test_moving_body_matches_native_sensors(self) -> None:
        import mujoco as mj

        sim = self.sim(free_v1=True)
        spec = load_spec(V1)
        site = spec.body("Pelvis").add_site(name="imu", pos=(-0.0245, 0.0515, 0.0425))
        for kind in (mj.mjtSensor.mjSENS_ACCELEROMETER, mj.mjtSensor.mjSENS_GYRO):
            spec.add_sensor(type=kind, objtype=mj.mjtObj.mjOBJ_SITE, objname=site.name)
        model = spec.compile()
        native: mj.MjData = mj.MjData(model)
        fastest = 0.0
        for i in range(30):
            for joint, angle in crouch(16 + 10 * math.sin(i / 3)).items():
                sim.set_target_deg(joint, angle)
            sim.step(0.01)
            data = sim.get_data()
            for name in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
                getattr(native, name)[:] = getattr(data, name)
            mj.mj_forward(model, native)
            accel, gyro = sim.read_imu()
            for value, expected in zip((*accel, *gyro), native.sensordata, strict=True):
                self.assertAlmostEqual(value, expected, places=9)
            fastest = max(fastest, *map(abs, gyro))
        self.assertGreater(fastest, 0.2)

    def test_reading_never_changes_the_motion(self) -> None:
        final = []
        for reads in (False, True):
            sim = self.sim(free_v1=True)
            for joint, angle in crouch(20).items():
                sim.set_target_deg(joint, angle)
            for _ in range(20):
                sim.step(0.01)
                if reads:
                    sim.read_imu()
            final.append((*sim.get_data().qpos, *sim.get_data().qvel))
        self.assertEqual(*final)

    def test_models_without_a_body_have_no_imu(self) -> None:
        bench = self.sim()
        self.assertFalse(bench.has_imu)
        with self.assertRaisesRegex(ValueError, "no IMU"):
            bench.read_imu()
        with self.assertRaisesRegex(ValueError, "supported or a free"):
            setup_mujoco(supported_v1=True, free_v1=True)

    def test_an_impact_saturates_the_sensor_instead_of_ending_the_run(self) -> None:
        runtime = RobotRuntime()
        hit = ((-900.0, 3.0, 400.0), (0.5, -80.0, 0.0))
        with (
            TemporaryDirectory() as tmp,
            patch.object(MuJoCoSimulation, "read_imu", return_value=hit),
            mujoco_bench(runtime, biped=BipedConfig.load(DEFAULT_BIPED), free_pelvis=True),
        ):
            run = load_run(runtime.start(seconds=0.02, root=Path(tmp)))
        sample = run.imus["pelvis-imu"][-1]
        self.assertEqual(sample.accel_m_s2, (-16 * 9.80665, 3, 16 * 9.80665))
        self.assertEqual(sample.gyro_rad_s, (0.5, -35, 0))


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo dependency")
class StandingStartTests(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = setup_mujoco(free_v1=True)
        self.addCleanup(self.sim.close)

    def soles(self) -> list[tuple[float, float]]:
        data = self.sim.get_data()
        sites = [data.site(f"{side}_sole") for side in "RL"]
        return [(float(s.xpos[2]), float(s.xmat[8])) for s in sites]

    def test_feet_are_flat_on_the_floor_and_the_pelvis_tilts_to_match(self) -> None:
        self.sim.place(crouch(40))
        base = self.sim.get_data().qpos[:7].copy()
        self.assertLess(base[2], 0.25)
        self.assertAlmostEqual(base[3], 1)
        # Straight legs with both ankles at -10 degrees lean the whole body.
        lean = dict.fromkeys((j for j in JOINT_NAMES if "Ankle_Pitch" in j), -10.0)
        self.sim.place({**crouch(0), **lean})
        w, x, y, z = map(float, self.sim.get_data().qpos[3:7])
        self.assertAlmostEqual(math.degrees(2 * math.asin(y)), 10)
        self.assertAlmostEqual(w * w + y * y, 1)
        for height, upright in self.soles():
            self.assertAlmostEqual(height, 0)
            self.assertAlmostEqual(upright, 1)

    def test_a_pose_that_cannot_stand_is_refused(self) -> None:
        with self.assertRaisesRegex(ValueError, "not parallel"):
            self.sim.place({"R_J5_Ankle_Pitch": -20.0})
        with self.assertRaisesRegex(ValueError, "off the floor"):
            self.sim.place({name: a for name, a in crouch(40).items() if name[0] == "R"})
        self.sim.step()
        with self.assertRaisesRegex(RuntimeError, "before its first step"):
            self.sim.place(crouch(0))

    def test_a_held_command_has_already_passed_the_delay(self) -> None:
        moved = []
        for held in ({KNEE: 30.0}, {}):
            sim = setup_mujoco(
                supported_v1=True, calibrations={KNEE: CalibrationProfile(delay_ms=100)}
            )
            self.addCleanup(sim.close)
            sim.place({KNEE: 20.0}, held_deg=held)
            sim.set_target_deg(KNEE, 30.0)
            sim.step(0.05)
            moved.append(sim.position_deg(KNEE))
        self.assertGreater(moved[0], 24)
        self.assertLess(moved[1], 21)


def shifted(run: RecordedRun, seconds: float) -> RecordedRun:
    """The same run on a clock with another origin, as on a real computer."""

    def move(record: R) -> R:
        return replace(record, time_s=record.time_s + seconds)

    return replace(
        run,
        events=tuple(Event(e.kind, move(e.data)) for e in run.events),
        samples={k: tuple(map(move, v)) for k, v in run.samples.items()},
        commands={k: tuple(map(move, v)) for k, v in run.commands.items()},
        imus={k: tuple(map(move, v)) for k, v in run.imus.items()},
    )


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo dependency")
class FreeReplayTests(unittest.TestCase):
    """One short free-standing run with 15 ms of delay, recorded once for every test."""

    folder: Path
    run_: RecordedRun

    @classmethod
    def setUpClass(cls) -> None:
        tmp = TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        runtime = RobotRuntime()
        runtime.load_systems("Workspace.Systems")
        config = BipedConfig.load(DEFAULT_BIPED).with_overrides(delay_ms=15, backlash_deg=0.4)
        with (
            redirect_stdout(io.StringIO()),
            mujoco_bench(runtime, biped=config, free_pelvis=True),
        ):
            cls.folder = runtime.start(seconds=1.2, root=Path(tmp.name))
        cls.run_ = load_run(cls.folder)

    def with_delay(self, delay_ms: float) -> dict[str, CalibrationProfile]:
        saved = recorded_calibrations(self.run_)
        return {name: replace(p, delay_ms=delay_ms) for name, p in saved.items()}

    def test_same_parameters_reproduce_the_run_exactly(self) -> None:
        result = replay_run(self.run_)
        self.assertEqual((result.rig, result.start_s), ("free", 0))
        self.assertEqual(tuple(result.angles_deg), JOINT_NAMES)
        self.assertEqual({len(c.time_s) for c in result.angles_deg.values()}, {121})
        self.assertEqual({len(c.time_s) for c in result.gyro_rad_s.values()}, {121})
        self.assertEqual((result.angle_error_deg, result.gyro_error_rad_s), (0, 0))
        # Both sides must be moving for zero to mean anything.
        self.assertGreater(max(result.angles_deg[KNEE].simulated), 15)
        self.assertGreater(max(map(abs, result.gyro_rad_s["y"].simulated)), 0.2)

    def test_error_grows_away_from_the_true_delay(self) -> None:
        errors = {
            delay: replay_run(self.run_, calibrations=self.with_delay(delay))
            for delay in (0, 10, 15, 20, 30)
        }
        for quantity in ("angle_error_deg", "gyro_error_rad_s"):
            far, near, true, late, later = (getattr(r, quantity) for r in errors.values())
            with self.subTest(quantity=quantity):
                self.assertGreater(far, near)
                self.assertGreater(near, true)
                self.assertGreater(late, true)
                self.assertGreater(later, late)

    def test_log_from_elsewhere_needs_a_rig_and_keeps_its_own_clock(self) -> None:
        with TemporaryDirectory() as tmp:
            run = replace(shifted(self.run_, 8123.4567), folder=Path(tmp), source="bench")
            with self.assertRaisesRegex(ValueError, "does not say how"):
                replay_run(run)
            result = replay_run(run, rig="free")
            self.assertEqual((result.angle_error_deg, result.gyro_error_rad_s), (0, 0))
            self.assertAlmostEqual(result.angles_deg[KNEE].time_s[1], 8123.4667)
            with self.assertRaisesRegex(ValueError, "moving at 8123.657"):
                replay_run(run, rig="free", start_s=8123.657)
            with self.assertRaisesRegex(ValueError, "Choose a window between 8123.457"):
                replay_run(run, rig="free", start_s=0)

    def test_unsuitable_logs_are_refused(self) -> None:
        run = self.run_
        servos = run.settings["servos"]
        assert isinstance(servos, list)
        imu = run.imus["pelvis-imu"]
        cases = (
            (run, "supported", "recorded on the free rig"),
            (run, "crane", "Unknown rig"),
            (
                replace(run, settings={**run.settings, "servos": servos[:-1]}),
                "free",
                "Missing L_J6_Ankle_Roll",
            ),
            (replace(run, settings={"servos": [{"name": "knee"}]}), "free", "incomplete servo"),
            (replace(run, imus={"a": imu, "b": imu}), "free", "one IMU"),
            (replace(run, imus={"a": (replace(imu[0], frame="chip"),)}), "free", "body frame"),
            (replace(run, samples={**run.samples, KNEE: ()}), "free", f"No readings from {KNEE}"),
        )
        for case, rig, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                replay_run(case, rig=rig)  # type: ignore[arg-type]
        without = replay_run(replace(run, imus={}), end_s=0.1)
        self.assertEqual((without.gyro_rad_s, without.gyro_error_rad_s), ({}, None))

    def test_command_saves_a_comparison_and_leaves_the_run_alone(self) -> None:
        def digest() -> dict[str, str]:
            return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files}

        files = sorted(self.folder.iterdir())
        before = digest()
        with redirect_stdout(io.StringIO()) as printed:
            folder = replay_command([str(self.folder), "--delay-ms", "0", "--end", "0.5"])
        self.assertEqual(digest(), before)
        self.assertEqual(sorted(self.folder.iterdir()), files)
        self.assertEqual(folder.parent, self.folder.parent / "replays")
        self.assertIn("free rig", printed.getvalue())
        info = json.loads((folder / "replay.json").read_text(encoding="utf-8"))
        self.assertEqual((info["run"], info["end_s"]), (self.folder.name, 0.5))
        self.assertGreater(info["angle_error_deg"], 0)
        knee = info["mujoco"]["joints"][KNEE]["calibration"]
        self.assertEqual((knee["delay_ms"], knee["backlash_deg"]), (0, 0.4))
        with (folder / "traces.csv").open(encoding="utf-8", newline="") as trace:
            rows = list(csv.DictReader(trace))
        self.assertEqual(len(rows), 15 * 51)
        self.assertEqual({r["unit"] for r in rows if "gyro" in r["channel"]}, {"rad/s"})
        page = (folder / "report.html").read_text(encoding="utf-8")
        self.assertIn('"replay":"Joints', page)
        for argv in ([str(self.folder / "nowhere")], [str(self.folder), "--rig", "bench"]):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as stop:
                replay_command(argv)
            self.assertEqual(stop.exception.code, 2)


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo dependency")
class BenchReplayTests(unittest.TestCase):
    """Two separate joints, one mounted in reverse, with torque cut during the run."""

    def setUp(self) -> None:
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with setup_mujoco() as sim:
            bridge = MuJoCoTransport(sim, (1, 2))
            bus = ServoBus(bridge)
            knee = STS3215(bus, ServoConfig(1, 2100, 1, "knee", V1_RIGHT_KNEE), clock=sim.now)
            ankle = STS3215(bus, ServoConfig(2, 2048, -1, "ankle", V1_LEFT_ANKLE), clock=sim.now)
            for servo in (knee, ankle):
                bridge.sync_servo(servo)
            with record_run(knee, ankle, root=Path(tmp.name)) as folder:
                for i in range(100):
                    knee.poll()
                    ankle.poll()
                    if i == 0:
                        knee.move_to_position(76.99)  # Rounds inward at the 77 degree limit.
                    if i == 60:
                        knee.stop()
                    if i % 4 == 0:
                        ankle.move_to_position(12 * math.sin(i / 9))
                    bridge.advance(0.01)
            bridge.close()
        self.run_ = load_run(folder)

    def test_reversed_joint_and_torque_off_reproduce_exactly(self) -> None:
        result = replay_run(self.run_, rig="bench")
        self.assertEqual(result.angle_error_deg, 0)
        self.assertEqual(result.gyro_rad_s, {})
        knee = result.angles_deg["knee"].simulated
        self.assertGreater(max(knee), 70)
        self.assertLess(knee[-1], max(knee) - 20)

    def test_window_starts_from_the_command_already_in_effect(self) -> None:
        # The knee has settled by 0.5 s, long after its only command.
        slow = {KNEE: CalibrationProfile(delay_ms=200)}
        result = replay_run(self.run_, rig="bench", calibrations=slow, start_s=0.5, end_s=0.59)
        self.assertEqual(len(result.angles_deg["knee"].time_s), 10)
        self.assertLess(result.angles_deg["knee"].max_error, 0.2)


if __name__ == "__main__":
    unittest.main()
