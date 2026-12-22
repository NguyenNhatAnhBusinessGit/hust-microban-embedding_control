import math
import unittest
from dataclasses import replace

from microban_control import (
    PRACTICE,
    STS3215,
    V1_RIGHT_KNEE,
    ActuatorLimitProfile,
    BusError,
    CommandRejected,
    Fault,
    FaultCode,
    Motion,
    PIDLoop,
    PIDProfile,
    Rejection,
    ServoBus,
    ServoConfig,
    SimTransport,
)
from microban_control.protocol import decode, packet
from microban_control.transport import SerialTransport


class Stream:
    def __init__(self, answer: bytes) -> None:
        self.left = answer
        self.output = b""

    def read(self, size: int) -> bytes:
        result, self.left = self.left[:1], self.left[1:]
        return result

    def write(self, data: bytes) -> int:
        self.output = data
        return len(data)


class WireTests(unittest.TestCase):
    def test_captured_replies_and_short_reads(self) -> None:
        stream = Stream(bytes.fromhex("ffff010200fc ffff020200fb ffff0103007883 ffff0104000007f3"))
        bus = ServoBus(SerialTransport(stream))
        self.assertEqual(bus.ping(1).data, b"")
        self.assertEqual(stream.output, bytes.fromhex("ffff010201fb"))
        self.assertEqual(bus.ping(2).data, b"")
        self.assertEqual(bus.read(1, 62, 1).data, b"\x78")
        self.assertEqual(bus.read(1, 56, 2).data, b"\x00\x07")
        with self.assertRaises(BusError) as exc:
            bus.ping(1)
        self.assertEqual(exc.exception.code, FaultCode.TIMEOUT)

    def test_reject_corruption(self) -> None:
        for answer, code in (
            (b"", FaultCode.TIMEOUT),
            (b"\xff", FaultCode.BAD_FRAME),
            (packet(2, 0), FaultCode.WRONG_ID),
            (bytes.fromhex("ffff010200ff"), FaultCode.CHECKSUM),
            (packet(1, 0) + b"\xff", FaultCode.BAD_FRAME),
        ):
            with self.subTest(code=code), self.assertRaises(BusError) as exc:
                decode(answer, 1)
            self.assertEqual(exc.exception.code, code)

    def test_invalid_config(self) -> None:
        for i in (-1, 254, 255, True):
            with self.assertRaises(ValueError):
                ServoConfig(i)
        with self.assertRaises(ValueError):
            ServoConfig(1, zero_ticks=1)
        with self.assertRaises(ValueError):
            ActuatorLimitProfile("bad", 1, -1)
        with self.assertRaises(ValueError):
            PIDProfile("unknown", math.nan, 1, 1)


class MotionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimTransport()
        self.bus = ServoBus(self.sim)
        self.a = STS3215(self.bus, ServoConfig(1), clock=self.sim.now)
        self.b = STS3215(self.bus, ServoConfig(2, direction=-1), clock=self.sim.now)

    def test_two_motors_and_single_arrival(self) -> None:
        reached: list[Motion] = []
        self.a.target_reached.connect(reached.append)
        self.a.move_to_position(22.5)
        self.sim.advance(0.25)
        self.assertEqual(self.a.poll().position_ticks, 2304)
        self.assertEqual(self.b.poll().position_ticks, 2048)
        self.b.move_to_position(22.5)
        self.sim.advance(0.25)
        self.assertEqual(self.b.poll().position_ticks, 1792)
        self.assertEqual(self.b.get_current_position(), 22.5)
        self.assertEqual(self.a.get_current_position(), 22.5)
        self.assertEqual(len(reached), 1)
        self.a.stop()
        self.assertFalse(self.sim.servos[1].enabled)
        self.assertTrue(self.sim.servos[2].enabled)

    def test_claim_release_and_close(self) -> None:
        with self.assertRaises(ValueError):
            STS3215(self.bus, ServoConfig(1))
        self.a.close()
        replacement = STS3215(self.bus, ServoConfig(1))
        self.a.close()
        self.assertTrue(replacement.ping())
        with self.assertRaises(RuntimeError):
            self.a.poll()
        self.assertTrue(self.a.sampled.destroyed)

    def test_no_io_on_invalid_commands(self) -> None:
        rejections: list[Rejection] = []
        self.a.limit_hit.connect(rejections.append)
        for target in (math.inf, math.nan, 90, -100):
            with self.assertRaises(CommandRejected):
                self.a.move_to_position(target)
        self.assertEqual(len(rejections), 2)
        self.assertFalse(self.sim.requests)

    def test_rounds_inward_at_urdf_limit(self) -> None:
        self.a.close()
        a = STS3215(self.bus, ServoConfig(1, profile=V1_RIGHT_KNEE), clock=self.sim.now)
        a.move_to_position(a.limits.max_deg)
        self.sim.advance(1)
        self.assertTrue(a.limits.contains(a.get_current_position()))
        self.assertFalse(a.faults)

    def test_faults_are_edges_and_telemetry_clears(self) -> None:
        failed: list[Fault] = []
        cleared: list[Fault] = []
        self.a.faulted.connect(failed.append)
        self.a.recovered.connect(cleared.append)
        v = self.sim.servos[1]
        v.status, v.temperature_c, v.current_a, v.load_fraction, v.voltage_v = (
            32,
            80,
            2.1,
            -0.95,
            10,
        )
        self.a.poll()
        self.a.poll()
        self.assertEqual(len(failed), 5)
        self.assertEqual(
            {f.code for f in failed},
            {
                FaultCode.HIGH_LOAD,
                FaultCode.HIGH_TEMPERATURE,
                FaultCode.HIGH_CURRENT,
                FaultCode.OVERLOAD,
                FaultCode.LOW_VOLTAGE,
            },
        )
        with self.assertRaises(CommandRejected):
            self.a.move_to_position(1)
        self.a.stop()
        v.status, v.temperature_c, v.current_a, v.load_fraction, v.voltage_v = 0, 25, 0, 0, 12
        self.a.poll()
        self.assertEqual(len(cleared), 5)
        self.assertFalse(self.a.faults)

    def test_timeout_preserves_sample_and_forces_refresh(self) -> None:
        last = self.a.poll()
        self.sim.servos[1].online = False
        with self.assertRaises(BusError):
            self.a.poll()
        self.assertIs(last, self.a.latest)
        self.sim.advance(1)
        self.a.check_health()
        self.assertEqual({f.code for f in self.a.faults}, {FaultCode.TIMEOUT, FaultCode.STALE})
        self.sim.servos[1].online = True
        self.a.ping()
        with self.assertRaises(CommandRejected):
            self.a.move_to_position(2)
        self.a.poll()
        self.assertFalse(self.a.faults)

    def test_jam_deadline_and_cancel(self) -> None:
        self.sim.servos[1].jammed = True
        self.a.move_to_position(15)
        for _ in range(5):
            self.sim.advance(0.4)
            self.a.poll()
            self.a.move_to_position(15)
        self.sim.advance(0.1)
        self.a.poll()
        self.assertEqual(self.a.faults[0].code, FaultCode.TARGET_TIMEOUT)
        self.a.stop()
        self.assertFalse(self.a.faults)
        self.assertIsNone(self.a.target_deg)

    def test_profile_creates_independent_loop_state(self) -> None:
        with self.assertRaises(ValueError):
            PIDLoop.from_profile(PRACTICE, 20)
        profile = replace(PRACTICE, pid_profile=PIDProfile("test", 0, 1, 0))
        one = PIDLoop.from_profile(profile, 20)
        two = PIDLoop.from_profile(profile, 20)
        one.step(1, 0, 1)
        self.assertEqual(one.step(1, 0, 1), 2)
        self.assertEqual(two.step(1, 0, 1), 1)
        one.reset()
        self.assertEqual(one.step(1, 0, 1), 1)

    def test_custom_loop_cannot_write_outside_limits(self) -> None:
        class BadLoop:
            def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
                return 500

            def reset(self) -> None:
                pass

        with self.assertRaises(CommandRejected):
            self.a.step_control(BadLoop(), 1, 0.02)
        self.assertEqual([decode(frame).code for frame in self.sim.requests], [2])
        self.assertIsNone(self.a.target_deg)

    def test_filtered_fault_repeats_after_recovery(self) -> None:
        events: list[Fault] = []
        self.a.faulted.connect(events.append, where=lambda f: f.code == FaultCode.OVERLOAD)
        for status in (1, 32, 32, 0, 32):
            self.sim.servos[1].status = status
            self.a.poll()
        self.assertEqual([f.code for f in events], [FaultCode.OVERLOAD] * 2)

    def test_custom_loop_is_bounded(self) -> None:
        loop = PIDLoop(PIDProfile("experiment", 2, 0, 0), 10)
        self.assertEqual(self.a.step_control(loop, 20, 0.1), 1)
        loop.reset()
        with self.assertRaises(CommandRejected):
            self.a.step_control(loop, 90, 0.1)
        self.assertEqual(PRACTICE.limit_profile.max_deg, 45)
        self.assertEqual(replace(PRACTICE, pid_profile=loop.gains).pid_profile, loop.gains)
