"""Policies are loaded, checked and mounted without a robot. MuJoCo is needed for one class."""

import io
import json
import logging
import math
import unittest
from collections.abc import Callable
from contextlib import redirect_stdout
from dataclasses import replace
from functools import partial
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from assemblies import BipedalRigidBody, BipedConfig
from microban_control import (
    IMU,
    Encoder,
    Graphs,
    ServoBus,
    ServoConfig,
    SimTransport,
    load_run,
)
from microban_control.servo import STS3215
from microban_policy import Policy, PolicyController, PolicyError, PolicyInput

from CoreService import RobotContext, RobotRuntime
from tools.make_dummy_policy import (
    ACTION_SCALE,
    POLICY_JOINTS,
    default_pose,
    dummy_model,
    write_dummy,
)

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "Workspace" / "Dictionaires" / "default_bipedal_configurations.json"
HAS_POLICY = all(find_spec(name) for name in ("onnxruntime", "yaml", "safetensors", "numpy"))
NEEDS = "Install the policy extra"
LEVEL = PolicyInput(default_pose(), dict.fromkeys(POLICY_JOINTS, 0.0), (0, 0, 0, 1), (0, 0, 0))


def build_biped() -> RobotContext:
    """The 12 joints without physics, as a Pi without MuJoCo would run them."""
    config = BipedConfig.load(CONFIG)
    sim = SimTransport(tuple(c.servo_id for c in config.servos))
    bus = ServoBus(sim)
    body = BipedalRigidBody(config, bus, clock=sim.now)
    knee = body.right.knee.pitch
    return RobotContext(
        sim,
        bus,
        knee,
        body.left.ankle.roll,
        Encoder("knee-encoder", knee.config.encoder, clock=sim.now),
        IMU("pelvis-imu", clock=sim.now),
        body=body,
    )


def _same(ctx: RobotContext) -> RobotContext:
    return ctx


class PolicyCase(unittest.TestCase):
    def setUp(self) -> None:
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.count = 0

    def write(self, model: bytes | None = None, *, rate_hz: float = 50.0) -> Path:
        self.count += 1
        return write_dummy(self.root / f"policy{self.count}", model, rate_hz=rate_hz)

    def edited(self, change: Callable[[dict[str, Any]], object]) -> Path:
        import yaml

        folder = self.write()
        path = folder / "policy.yaml"
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        change(data)
        path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
        return folder


def _port(data: dict[str, Any], name: str) -> dict[str, Any]:
    model = data["models"]["policy"]
    row: dict[str, Any] = next(p for p in model["inputs"] + model["outputs"] if p["name"] == name)
    return row


@unittest.skipUnless(HAS_POLICY, NEEDS)
class LoadTests(PolicyCase):
    def test_bundled_dummy_holds_the_default_pose(self) -> None:
        policy = Policy.load(ROOT / "policies" / "dummy_v1")
        self.assertEqual((policy.spec.name, policy.spec.rate_hz), ("dummy_v1", 50))
        self.assertEqual(policy.spec.joints, POLICY_JOINTS)
        assert policy.start_pose is not None
        self.assertEqual(policy.start_pose, default_pose())
        odd = PolicyInput(
            {n: 0.3 for n in POLICY_JOINTS},
            {n: -2.0 for n in POLICY_JOINTS},
            (0.6, 0.0, 0.0, 0.8),
            (1, 2, 3),
            (0.5, 0, 0.1),
        )
        for now in (LEVEL, odd):
            for name, angle in policy.step(now).items():
                self.assertAlmostEqual(angle, default_pose()[name], places=6)
        kp, kd = policy.gains["R_J4_Knee_Pitch"]
        assert kp is not None and kd is not None
        self.assertAlmostEqual(kp, 16.758216, places=4)
        self.assertAlmostEqual(kd, 0.131331, places=5)

    def test_every_input_reaches_the_right_number(self) -> None:
        """Compare with the same network written out in NumPy."""
        import numpy as np

        folder = self.write(dummy_model(weight=1.0))
        policy = Policy.load(folder)
        rng = np.random.default_rng(4)
        # Rebuild the weights from the generator's seed.
        gen = np.random.default_rng(0)
        size, layers = 45, []
        for width in (256, 128, 128):
            layers.append(gen.normal(0, size**-0.5, (size, width)).astype(np.float32))
            size = width
        layers.append(gen.normal(0, size**-0.5, (size, 12)).astype(np.float32))
        pose = np.array([default_pose()[n] for n in POLICY_JOINTS])
        last = np.zeros(12)
        for _ in range(20):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            angles, speeds = rng.normal(size=(2, 12))
            gyro, command = rng.normal(size=(2, 3))
            x, y, z, w = q
            down = np.array([2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1])
            h = np.concatenate([gyro, down, command, angles - pose, speeds, last])
            for layer in layers[:-1]:
                h = h @ layer
                h = np.where(h > 0, h, np.expm1(h))
            last = h @ layers[-1]
            # Give the joints in another order. They must be matched by name.
            order = rng.permutation(12)
            result = policy.step(
                PolicyInput(
                    {POLICY_JOINTS[i]: float(angles[i]) for i in order},
                    {POLICY_JOINTS[i]: float(speeds[i]) for i in order},
                    (float(x), float(y), float(z), float(w)),
                    (float(gyro[0]), float(gyro[1]), float(gyro[2])),
                    (float(command[0]), float(command[1]), float(command[2])),
                )
            )
            got = [result[n] for n in POLICY_JOINTS]
            np.testing.assert_allclose(got, pose + ACTION_SCALE * last, atol=2e-5)

    def test_component_order_comes_from_the_yaml(self) -> None:
        plain = Policy.load(self.write(dummy_model(weight=1.0)))

        def swap(data: dict[str, Any]) -> None:
            _port(data, "root_quat_w")["axes"][-1]["names"] = ["qw", "qx", "qy", "qz"]

        swapped = Policy.load(self._with_model(swap, dummy_model(weight=1.0)))
        turned = PolicyInput(LEVEL.joint_pos, LEVEL.joint_vel, (0.1, 0.2, 0.3, 0.9), (0, 0, 0))
        same = PolicyInput(LEVEL.joint_pos, LEVEL.joint_vel, (0.9, 0.1, 0.2, 0.3), (0, 0, 0))
        self.assertEqual(plain.step(same), swapped.step(turned))

    def _with_model(self, change: Callable[[dict[str, Any]], object], model: bytes) -> Path:
        import hashlib

        def both(data: dict[str, Any]) -> None:
            change(data)
            digest = hashlib.sha256(model).hexdigest()
            data["models"]["policy"]["parameters"]["sha256sum"] = digest

        folder = self.edited(both)
        (folder / "policy.onnx").write_bytes(model)
        return folder

    def test_reset_restores_the_memory(self) -> None:
        bias = [0.1] * 12
        policy = Policy.load(self.write(dummy_model(bias=bias, memory=1.0)))
        name = POLICY_JOINTS[0]
        first, second = policy.step(LEVEL)[name], policy.step(LEVEL)[name]
        self.assertAlmostEqual(second - first, 0.1 * ACTION_SCALE, places=6)
        policy.reset()
        self.assertEqual(policy.step(LEVEL)[name], first)

    def test_bad_numbers_are_refused(self) -> None:
        for bad in (math.nan, math.inf):
            with self.subTest(output=bad):
                policy = Policy.load(self.write(dummy_model(bias=[bad] + [0.0] * 11)))
                with self.assertRaisesRegex(PolicyError, "bad number"):
                    policy.step(LEVEL)
            with self.subTest(input=bad), self.assertRaisesRegex(PolicyError, "root_ang_vel_b"):
                policy = Policy.load(ROOT / "policies" / "dummy_v1")
                policy.step(
                    PolicyInput(LEVEL.joint_pos, LEVEL.joint_vel, (0, 0, 0, 1), (bad, 0, 0))
                )

    def test_unusable_exports_are_refused(self) -> None:
        def drop_names(name: str) -> Callable[[dict[str, Any]], object]:
            return lambda d: _port(d, name)["axes"][-1].pop("names")

        def model(d: dict[str, Any]) -> dict[str, Any]:
            value: dict[str, Any] = d["models"]["policy"]
            return value

        cases: dict[str, tuple[Callable[[dict[str, Any]], object], str]] = {
            "body speed": (
                lambda d: _port(d, "root_ang_vel_b").update(
                    isaaclab_connection="state:robot:root_lin_vel_b"
                ),
                "no match for input",
            ),
            "torque output": (
                lambda d: _port(d, "joint_pos_target").update(
                    isaaclab_connection="write:robot:set_joint_effort_target_index"
                ),
                "no match for output",
            ),
            "no connection": (
                lambda d: _port(d, "joint_pos").pop("isaaclab_connection"),
                "no connection given",
            ),
            "quaternion order": (drop_names("root_quat_w"), "root_quat_w"),
            "joint names": (drop_names("joint_pos"), "joint name"),
            "two robots": (lambda d: _port(d, "joint_pos").update(shape=[2, 12]), "one robot"),
            "variable shape": (
                lambda d: _port(d, "joint_pos").update(shape=[1, -1]),
                "fixed shape",
            ),
            "float64": (lambda d: _port(d, "joint_pos").update(dtype="float64"), "float32"),
            "shape mismatch": (
                lambda d: _port(d, "last_action").update(shape=[1, 11]),
                "changes shape",
            ),
            "TorchScript": (lambda d: model(d)["parameters"].update(backend="jit"), "as ONNX"),
            "checksum": (lambda d: model(d)["parameters"].update(sha256sum="0"), "checksum"),
            "outside": (
                lambda d: model(d)["parameters"].update(model_path="../policy.onnx"),
                "outside",
            ),
            "missing model": (
                lambda d: model(d)["parameters"].update(model_path="other.onnx"),
                "missing file",
            ),
            "two models": (lambda d: d["models"].update(second=model(d)), "one model"),
            "no rate": (lambda d: d["pipeline"].update(configs={}), "how often"),
            "odd rate": (lambda d: d["pipeline"].update(configs={"frequency": 33.3}), "whole"),
            "zero rate": (lambda d: d["pipeline"].update(configs={"frequency": 0}), "whole"),
            "no feedback": (lambda d: d["pipeline"].update(feedback_flow={}), "feedback link"),
        }
        for name, (change, message) in cases.items():
            with self.subTest(name), self.assertRaisesRegex(PolicyError, message):
                Policy.load(self.edited(change))

    def test_broken_files_are_refused(self) -> None:
        with self.assertRaisesRegex(PolicyError, "No policy folder"):
            Policy.load(self.root / "nothing")
        (self.root / "empty").mkdir()
        with self.assertRaisesRegex(PolicyError, "found 0"):
            Policy.load(self.root / "empty")

        folder = self.write()
        model = folder / "policy.onnx"
        model.write_bytes(model.read_bytes()[:-100])
        with self.assertRaisesRegex(PolicyError, "Copy the policy again"):
            Policy.load(folder)
        with self.assertRaisesRegex(PolicyError, "Cannot open"):
            Policy.load(self.write(b"not a network"))

        folder = self.write()
        (folder / "initial_values.safetensors").write_bytes(b"broken")
        with self.assertRaisesRegex(PolicyError, "Cannot read"):
            Policy.load(folder)
        for text in ("{", "[]", '{"R_J4_Knee_Pitch": 0}', "null"):
            folder = self.write()
            (folder / "start_pose.json").write_text(text, encoding="utf-8")
            with self.subTest(start_pose=text), self.assertRaisesRegex(PolicyError, "start_pose"):
                Policy.load(folder)

    def test_an_existing_policy_is_never_overwritten(self) -> None:
        folder = self.write()
        with self.assertRaises(FileExistsError):
            write_dummy(folder)


@unittest.skipUnless(HAS_POLICY, NEEDS)
class MountTests(PolicyCase):
    def run_policy(
        self,
        folder: Path,
        seconds: float = 2.0,
        prepare: Callable[[RobotContext, RobotRuntime], object] = lambda ctx, runtime: None,
    ) -> tuple[RobotContext, dict[str, Any], Path]:
        ctx, runtime = build_biped(), RobotRuntime()
        runtime.load_init(lambda: ctx)
        runtime.load_systems("Workspace.Systems")
        runtime.mount_policy(Policy.load(folder))
        prepare(ctx, runtime)
        with redirect_stdout(io.StringIO()):
            path = runtime.start(seconds=seconds, root=self.root / "runs")
        info: dict[str, Any] = json.loads((path / "runtime.json").read_text())
        return ctx, info, path

    def test_policy_is_the_only_writer_at_its_own_rate(self) -> None:
        _, info, path = self.run_policy(self.write())
        run = load_run(path)
        self.assertEqual(run.status, "complete")
        for name, angle in default_pose().items():
            with self.subTest(joint=name):
                self.assertEqual(len(run.commands[name]), 100)
                self.assertAlmostEqual(
                    run.commands[name][-1].target_deg, math.degrees(angle), places=4
                )
                # One encoder step is 0.09 deg.
                self.assertAlmostEqual(
                    run.samples[name][-1].position_deg, math.degrees(angle), delta=0.09
                )
        control = [s for s in info["schedule"] if s["phase"] == "control"]
        self.assertEqual(
            [(s["hz"], "PolicyController" in s["callback"]) for s in control], [(50, True)]
        )
        self.assertEqual(info["policy"]["held_at_limit"], {})
        self.assertGreater(info["policy"]["steps"], 50)

    def test_start_is_slow_and_ends_with_a_reset(self) -> None:
        policy_folder = self.write(dummy_model(bias=[0.01] * 12, memory=1.0))

        def use_first(ctx: RobotContext, runtime: RobotRuntime) -> None:
            assert runtime.policy is not None
            for _ in range(50):
                runtime.policy.step(LEVEL)

        _, info, path = self.run_policy(policy_folder, prepare=use_first)
        knee = [c.target_deg for c in load_run(path).commands["R_J4_Knee_Pitch"]]
        steps = info["policy"]["steps"]
        approach = knee[: len(knee) - steps]
        self.assertLessEqual(
            max(b - a for a, b in zip([0.0, *approach], approach, strict=False)), 30 / 50 + 1e-9
        )
        start = math.degrees(default_pose()["R_J4_Knee_Pitch"])
        self.assertAlmostEqual(approach[-1], start)
        # Memory from loading or a previous run would make this first step larger.
        self.assertAlmostEqual(
            knee[len(approach)] - start, math.degrees(0.01 * ACTION_SCALE), places=4
        )

    def test_target_past_a_limit_is_held_with_one_warning(self) -> None:
        bias = [20.0] * 12
        with self.assertLogs("microban_policy.controller", "WARNING") as logs:
            ctx, info, path = self.run_policy(self.write(dummy_model(bias=bias)), seconds=6)
        self.assertEqual(sum("Held at its limit" in line for line in logs.output), 12)
        run = load_run(path)
        self.assertEqual(run.status, "complete")
        assert ctx.body is not None
        for name, motor in ctx.body.joints.items():
            self.assertAlmostEqual(run.commands[name][-1].target_deg, motor.limits.max_deg)
            self.assertEqual(
                info["policy"]["held_at_limit"][name]["steps"], info["policy"]["steps"]
            )
        graphs = json.loads((path / "graphs.json").read_text(encoding="utf-8"))
        past = next(g for g in graphs if g["name"] == "Policy target past the limit")
        self.assertEqual(set(past["series"]), set(POLICY_JOINTS))
        self.assertGreater(past["series"]["R_J4_Knee_Pitch"][-1][1], 90)

    def test_policy_sees_sensor_values_in_isaac_units(self) -> None:
        ctx = replace(build_biped(), read_orientation=lambda: (0.0, 0.6, 0.0, 0.8))
        controller = PolicyController(
            Policy.load(self.write()), ctx, frequency=100, graphs=Graphs()
        )
        controller.command = (0.5, 0.0, 0.1)
        servo = ctx.sim.servos[24]  # Right knee
        servo.ticks, servo.speed_ticks_s = 2048 + 512, 1024
        ctx.read()
        ctx.imu.update((0, 0, 9.8), (0.1, 0.2, 0.3))
        now = controller._observe()
        self.assertAlmostEqual(now.joint_pos["R_J4_Knee_Pitch"], math.pi / 4)
        self.assertAlmostEqual(now.joint_vel["R_J4_Knee_Pitch"], math.pi / 2)
        self.assertEqual(now.joint_pos["L_J4_Knee_Pitch"], 0)
        self.assertEqual(now.orientation_xyzw, (0.0, 0.6, 0.0, 0.8))
        self.assertEqual(now.gyro_rad_s, (0.1, 0.2, 0.3))
        self.assertEqual(now.command, (0.5, 0.0, 0.1))

    def test_rounding_at_a_limit_is_not_reported(self) -> None:
        names = list(POLICY_JOINTS)
        limits = {c.name or "": c.profile.limit_profile for c in BipedConfig.load(CONFIG).servos}
        bias = [
            (math.radians(limits[n].max_deg + 0.002) - default_pose()[n]) / ACTION_SCALE
            for n in names
        ]
        with self.assertNoLogs("microban_policy.controller", "WARNING"):
            _, info, _ = self.run_policy(self.write(dummy_model(bias=bias)))
        self.assertEqual(info["policy"]["held_at_limit"], {})

    def test_bad_output_stops_the_run_and_every_motor(self) -> None:
        folder = self.write(dummy_model(bias=[math.nan] + [0.0] * 11))
        with self.assertRaisesRegex(PolicyError, "bad number"):
            self.run_policy(folder)
        (path,) = (self.root / "runs").iterdir()
        summary = json.loads((path / "summary.json").read_text())
        self.assertEqual(summary["status"], "interrupted")
        for name in POLICY_JOINTS:
            self.assertEqual(summary["motors"][name]["events"]["stopped"], 1)
        # No joint received part of the bad step.
        counts = {len(c) for c in load_run(path).commands.values()}
        self.assertEqual(len(counts), 1)

    def test_servo_fault_still_stops_the_run(self) -> None:
        def unplug(ctx: RobotContext, runtime: RobotRuntime) -> None:
            def pull(dt_s: float) -> None:
                if ctx.sim.now() > 1:
                    ctx.sim.servos[24].online = False

            runtime.connect_stepped(pull)

        with self.assertLogs(level=logging.ERROR), self.assertRaisesRegex(Exception, "No reply"):
            self.run_policy(self.write(), prepare=unplug)

    def test_wrong_robot_or_rate_is_refused_before_any_message(self) -> None:
        def rename(data: dict[str, Any]) -> None:
            for name in ("joint_pos_target", "kp_gains", "kd_gains"):
                names = _port(data, name)["axes"][-1]["names"]
                names[0] = "Neck"

        def unknown_input(data: dict[str, Any]) -> None:
            _port(data, "joint_vel")["axes"][-1]["names"][0] = "Neck"

        no_pose = self.edited(rename)
        (no_pose / "start_pose.json").unlink()
        far = self.write()
        pose = {**default_pose(), "R_J4_Knee_Pitch": -0.5}
        (far / "start_pose.json").write_text(json.dumps(pose), encoding="utf-8")
        for folder, message in (
            (no_pose, "drives other joints"),
            (self.edited(unknown_input), "does not have"),
            (self.write(rate_hz=30), "unevenly"),
            (self.write(rate_hz=200), "unevenly"),
            (far, "past its limit"),
        ):
            with self.subTest(message):
                ctx, runtime = build_biped(), RobotRuntime()
                runtime.load_init(partial(_same, ctx))
                runtime.mount_policy(Policy.load(folder))
                with self.assertRaisesRegex(PolicyError, message):
                    runtime.start(seconds=0.1, root=self.root / "refused")
                self.assertEqual(ctx.sim.requests, [])
                self.assertFalse((self.root / "refused").exists())

    def test_two_joint_bench_and_second_policy_are_refused(self) -> None:
        policy = Policy.load(self.write())
        runtime = RobotRuntime()
        runtime.load_init("Workspace.Init")
        runtime.mount_policy(policy)
        with self.assertRaisesRegex(RuntimeError, "one policy"):
            runtime.mount_policy(policy)
        with self.assertRaisesRegex(PolicyError, "--biped"):
            runtime.start(seconds=0.1, root=self.root)

    def test_missing_pose_and_other_gains_only_warn(self) -> None:
        folder = self.write()
        (folder / "start_pose.json").unlink()

        def soften(ctx: RobotContext, runtime: RobotRuntime) -> None:
            assert runtime.policy is not None
            runtime.policy.gains["R_J4_Knee_Pitch"] = (5.0, None)

        with self.assertLogs("microban_policy.controller", "WARNING") as logs:
            self.run_policy(folder, prepare=soften)
        self.assertEqual(len(logs.output), 2)
        self.assertIn("every joint at zero", logs.output[0])
        self.assertIn("for R_J4_Knee_Pitch", logs.output[1])


class TrackingTests(unittest.TestCase):
    """The limit rules that let a stream of targets be held, without a policy."""

    def setUp(self) -> None:
        config = next(c for c in BipedConfig.load(CONFIG).servos if c.name == "R_J4_Knee_Pitch")
        self.sim = SimTransport((config.servo_id,))
        self.knee = STS3215(ServoBus(self.sim), config, clock=self.sim.now)
        self.config: ServoConfig = config

    def at(self, angle: float) -> list[str]:
        servo = self.sim.servos[self.config.servo_id]
        servo.ticks = 2048 + round(angle * 4096 / 360)
        self.knee.poll()
        return [f.code.value for f in self.knee.faults]

    def test_overtravel_is_allowed_only_while_tracking(self) -> None:
        self.assertEqual(self.at(-1), ["out_of_range"])
        self.assertEqual(self.at(0), [])
        self.knee.track_position(0)
        self.assertEqual(self.at(-2.5), [])
        self.assertEqual(self.at(-3.5), ["out_of_range"])
        self.assertEqual(self.at(0), [])
        self.knee.move_to_position(0)
        self.assertEqual(self.at(-1), ["out_of_range"])
        self.assertEqual(self.at(0), [])
        self.knee.track_position(0)
        self.knee.stop()
        self.assertEqual(self.at(-1), ["out_of_range"])

    def test_only_an_ordinary_move_has_a_deadline(self) -> None:
        self.sim.servos[self.config.servo_id].jammed = True
        self.knee.track_position(20)
        for _ in range(10):
            self.sim.advance(0.4)
            self.knee.poll()
        self.assertEqual(self.knee.faults, ())
        self.knee.move_to_position(30)
        self.sim.advance(2.1)
        self.knee.poll()
        self.assertEqual([f.code.value for f in self.knee.faults], ["target_timeout"])

    def test_a_tracked_target_still_obeys_the_limit(self) -> None:
        self.knee.poll()
        with self.assertRaisesRegex(ValueError, "Outside"):
            self.knee.track_position(-0.5)


@unittest.skipUnless(HAS_POLICY and find_spec("mujoco"), "Install the policy and mujoco extras")
class PhysicsTests(PolicyCase):
    def test_joints_held_at_their_limits_do_not_end_the_run(self) -> None:
        from Workspace.Init.mujoco_bench import mujoco_bench

        for free in (False, True):
            with self.subTest(free_pelvis=free):
                runtime = RobotRuntime()
                runtime.load_systems("Workspace.Systems")
                bias = [20.0 if i % 2 else -20.0 for i in range(12)]
                runtime.mount_policy(Policy.load(self.write(dummy_model(bias=bias))))
                with (
                    redirect_stdout(io.StringIO()),
                    self.assertLogs("microban_policy.controller", "WARNING"),
                    mujoco_bench(runtime, biped=BipedConfig.load(CONFIG), free_pelvis=free),
                ):
                    path = runtime.start(seconds=3.5, root=self.root / "runs")
                self.assertEqual(load_run(path).status, "complete")

    def test_orientation_matches_what_the_accelerometer_feels(self) -> None:
        """Gravity from the quaternion must point where a still IMU says down is."""
        from microban_sim import setup_mujoco

        with setup_mujoco(free_v1=True) as sim:
            self.assertEqual(sim.read_orientation(), (0, 0, 0, 1))
            data = sim.get_data()
            half = math.radians(20) / 2
            data.qpos[3:7] = (math.cos(half), 0, math.sin(half), 0)  # Nose down by 20 deg.
            x, y, z, w = sim.read_orientation()
            up = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y))
            for value, expected in zip(
                up, (-math.sin(2 * half), 0, math.cos(2 * half)), strict=True
            ):
                self.assertAlmostEqual(value, expected)
        with setup_mujoco(supported_v1=True) as sim:
            self.assertEqual(sim.read_orientation(), (0, 0, 0, 1))


if __name__ == "__main__":
    unittest.main()
