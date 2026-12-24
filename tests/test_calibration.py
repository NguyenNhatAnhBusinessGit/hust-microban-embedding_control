"""Pure dynamics, topology and candidate encoding. No simulator or ports required."""

from __future__ import annotations

import json
import math
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from assemblies import JOINT_NAMES, BipedalRigidBody, BipedConfig
from equations import CalibrationProfile, DriveDynamics, DriveOutput
from microban_control import CommandRejected, Motion, Rejection, ServoBus, SimTransport

from Workspace.Init.mujoco_bench import DEFAULT_BIPED

KNEE = "R_J4_Knee_Pitch"
ANKLE = "L_J6_Ankle_Roll"


def step(drive: DriveDynamics, target: float, position: float = 0, speed: float = 0) -> DriveOutput:
    return drive.step(
        target, math.radians(position), speed, rated_nm=1, stall_nm=3, no_load_rad_s=5
    )


class EquationTests(unittest.TestCase):
    def test_history_is_per_joint_and_starts_from_observed_pose(self) -> None:
        p = CalibrationProfile(delay_ms=1.1)
        a, b = DriveDynamics(p, 0.0005), DriveDynamics(p, 0.0005)
        self.assertEqual(a.delay_steps, 3)
        self.assertEqual(
            [step(a, x, 4).delayed_deg for x in (10, 11, 12, 13, 14)], [4, 4, 4, 10, 11]
        )
        self.assertEqual(step(b, 7, 2).delayed_deg, 2)
        a.reset()
        self.assertEqual(step(a, 3, 1).delayed_deg, 1)

    def test_primed_drive_starts_with_the_command_already_through_the_delay(self) -> None:
        drive = DriveDynamics(CalibrationProfile(delay_ms=2, backlash_deg=1), 0.001)
        limits = {"rated_nm": 1.0, "stall_nm": 3.0, "no_load_rad_s": 4.0}
        drive.prime(10, math.radians(4))
        outputs = [drive.step(t, math.radians(4), 0, **limits) for t in (20, 20, 20)]
        self.assertEqual([o.delayed_deg for o in outputs], [10, 10, 20])
        self.assertEqual([o.effective_deg for o in outputs], [9.5, 9.5, 19.5])

    def test_whole_step_delays_survive_float_rounding(self) -> None:
        for dt_s in (0.0001, 0.0003, 0.0005, 0.002):
            for steps in range(300):
                with self.subTest(dt_s=dt_s, steps=steps):
                    profile = CalibrationProfile(delay_ms=steps * dt_s * 1000)
                    self.assertEqual(profile.delay_steps(dt_s), steps)
        self.assertEqual(CalibrationProfile(delay_ms=15.2).delay_steps(0.0005), 31)

    def test_play_holds_on_reversal_until_full_slack_taken_up(self) -> None:
        drive = DriveDynamics(CalibrationProfile(backlash_deg=2), 0.001)
        targets = (0, 1, 4, 4, 3, 2, 1, -4, -3, -2, -1)
        self.assertEqual(
            [step(drive, x).effective_deg for x in targets], [0, 0, 3, 3, 3, 3, 2, -3, -3, -3, -2]
        )
        drive.reset()
        self.assertEqual(step(drive, 5, 5).effective_deg, 5)
        ideal = DriveDynamics(CalibrationProfile(), 0.001)
        self.assertEqual([step(ideal, x).effective_deg for x in targets], list(targets))

    def test_pd_units_and_directional_saturation(self) -> None:
        drive = DriveDynamics(CalibrationProfile(kp_nm_rad=2, kd_nm_s_rad=0.1), 0.001)
        out = step(drive, 20, 10, 0.5)
        self.assertAlmostEqual(out.requested_nm, 2 * math.radians(10) - 0.05)
        self.assertEqual(out.applied_nm, out.requested_nm)
        self.assertEqual(step(drive, 80).applied_nm, 1)
        self.assertAlmostEqual(step(drive, 80, 0, 4.5).applied_nm, 0.3)
        self.assertEqual(step(drive, 80, 0, 5).applied_nm, 0)
        self.assertEqual(step(drive, -80, 0, 5).applied_nm, -1)

    def test_reject_invalid_values(self) -> None:
        for v in (-1.0, float("nan"), float("inf"), True):
            with self.subTest(v=v), self.assertRaises(ValueError):
                CalibrationProfile(friction_nm=v)
        with self.assertRaises(ValueError):
            CalibrationProfile(delay_ms=1001)
        with self.assertRaises(ValueError):
            DriveDynamics(CalibrationProfile(), 0)
        with self.assertRaises(ValueError):
            step(DriveDynamics(CalibrationProfile(), 0.001), float("nan"))


class AssemblyTests(unittest.TestCase):
    def setUp(self) -> None:
        self.config = BipedConfig.load(DEFAULT_BIPED)
        self.sim = SimTransport(tuple(c.servo_id for c in self.config.servos))
        self.bus = ServoBus(self.sim)
        self.body = BipedalRigidBody(self.config, self.bus, clock=self.sim.now)
        for motor in self.body.motors:
            self.addCleanup(motor.close)

    def test_default_topology_owns_no_extra_io(self) -> None:
        b = self.body
        self.assertEqual(len(b.get_body_parts()), 6)
        self.assertIs(b.get_body_part("left.ankle"), b.left.ankle)
        self.assertIs(b.right.knee.pitch, b.joints[KNEE])
        self.assertEqual(b.right.motors + b.left.motors, b.motors)
        self.assertEqual(tuple(b.snapshot()), JOINT_NAMES)
        self.assertEqual(b.right.knee.pitch.servo_id, 24)
        self.assertEqual(b.left.ankle.roll.servo_id, 16)
        self.assertNotEqual(b.right.hip.yaw.limits.max_deg, b.left.hip.yaw.limits.max_deg)
        self.assertTrue(all(p == CalibrationProfile() for p in self.config.calibrations.values()))
        self.assertEqual(self.sim.requests, [])
        self.assertTrue(all(s is None for s in b.snapshot().values()))
        with self.assertRaises(KeyError):
            b.get_body_part("left.elbow")
        with self.assertRaises(RuntimeError):
            b.inertial_state()

    def test_part_commands_keep_device_signals_and_preflight_all_axes(self) -> None:
        b = self.body
        events: list[Motion] = []
        limits: list[Rejection] = []
        b.right.knee.pitch.commanded.connect(events.append)
        b.left.ankle.roll.limit_hit.connect(limits.append)
        with self.assertRaises(CommandRejected):
            b.left.ankle.set_pose(pitch_deg=-5, roll_deg=30)
        with self.assertRaises(CommandRejected):
            b.set_pose({KNEE: 20, ANKLE: -30})
        self.assertEqual(len(limits), 2)
        self.assertEqual(self.sim.requests, [])
        b.right.knee.flex(25)
        b.right.knee.extend()
        self.assertEqual([m.target_deg for m in events], [25, 0])
        b.left.ankle.set_pose(pitch_deg=-15, roll_deg=8)
        self.assertLess(self.sim.servos[16].goal, 2048)
        b.right.hip.turn(5)
        b.home()
        self.assertTrue(all(m.target_deg == 0 for m in b.motors))

    def test_bad_or_duplicate_configuration_rejected(self) -> None:
        source = DEFAULT_BIPED.read_text(encoding="utf-8")
        data = json.loads(source)
        with TemporaryDirectory() as temp:
            path = Path(temp) / "config.json"
            for key, value in (
                ("id", 21),
                ("direction", 0),
                ("zero_ticks", -1),
                ("limits_rad", [1, -1]),
                ("calibration", {"typo": 1}),
                ("calibration", {"delay_ms": -2}),
            ):
                data["joints"][KNEE] = {**json.loads(source)["joints"][KNEE], key: value}
                path.write_text(json.dumps(data))
                with self.subTest(key=key), self.assertRaises(ValueError):
                    BipedConfig.load(path)
            for raw in (
                source.replace('"version": 1', '"version": 1, "version": 1'),
                source.replace(KNEE, "bad_joint"),
            ):
                path.write_text(raw)
                with self.assertRaises(ValueError):
                    BipedConfig.load(path)

    def test_vector_order_roundtrip_subset_and_independent_candidates(self) -> None:
        base = self.config
        self.assertEqual(len(base.vector()), 4)
        self.assertEqual(len(base.vector("expanded")), 49)
        self.assertEqual(len(set(base.parameter_names("expanded"))), 49)
        candidate = base.with_vector([8, 12, 0.03, 0.01])
        self.assertTrue(
            all(p.delay_ms == 8 and p.kp_nm_rad == 12 for p in candidate.calibrations.values())
        )
        self.assertEqual(candidate.with_vector(candidate.vector()), candidate)
        values = list(base.vector("expanded"))
        values[base.parameter_names("expanded").index(KNEE + ".backlash_deg")] = 1.7
        new = base.with_vector(values, "expanded")
        self.assertEqual(new.vector("expanded"), tuple(values))
        self.assertEqual(new.calibrations[KNEE].backlash_deg, 1.7)
        self.assertEqual(new.calibrations["L_J4_Knee_Pitch"].backlash_deg, 0)
        self.assertEqual(new.with_vector(new.vector()), new)
        self.assertEqual(base.calibrations[KNEE].backlash_deg, 0)
        different = base.with_calibration(ANKLE, replace(base.calibrations[ANKLE], delay_ms=9))
        with self.assertRaisesRegex(ValueError, "delay_ms"):
            different.vector("expanded")
        for invalid in ((1.0, 2.0), (-1.0, 15.0, 0.02, 0.3), (True, 10, 0.02, 0.2)):
            with self.assertRaises(ValueError):
                base.with_vector(invalid)
