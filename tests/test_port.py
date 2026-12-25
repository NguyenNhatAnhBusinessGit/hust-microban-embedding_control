"""The real-servo connection, tested on a fake cable. No port is opened."""

import contextlib
import io
import unittest
from collections.abc import Iterator
from unittest import mock

from microban_control import (
    BusError,
    CommandRejected,
    FaultCode,
    GateError,
    Hardware,
    MotionPermit,
    ServoBus,
    ServoConfig,
    ServoLink,
    ServoPort,
    SimTransport,
    connect,
)
from microban_control.port import open_serial
from microban_control.protocol import decode, packet

from tools import read_servo

KNEE = ServoConfig(24, name="knee")
ANKLE = ServoConfig(25, name="ankle")


class Cable:
    """A fake stream. Virtual servos answer through it, one short read at a time."""

    def __init__(self, *ids: int) -> None:
        self.chip = SimTransport(ids or (24, 25))
        self.waiting = b""
        self.sent: list[bytes] = []
        self.closes = 0
        self.echo = self.mute = self.unplugged = self.flush_fails = False
        self.wrong_id: int | None = None

    def reset_input_buffer(self) -> None:
        if self.flush_fails:
            raise RuntimeError("stands in for termios.error")
        self.waiting = b""

    def write(self, data: bytes) -> int:
        if self.unplugged:
            raise OSError("device removed")
        self.sent.append(data)
        frame = decode(data)
        answer = self.chip.exchange(data)
        if answer and frame.code == 2 and frame.data == b"\x05\x01":
            answer = packet(frame.servo_id, 0, bytes((frame.servo_id,)))
        if self.wrong_id is not None:
            answer = packet(self.wrong_id, 0, decode(answer).data)
        self.waiting += (data if self.echo else b"") + (b"" if self.mute else answer)
        return len(data)

    def read(self, size: int) -> bytes:
        result, self.waiting = self.waiting[:1], self.waiting[1:]
        return result

    def close(self) -> None:
        self.closes += 1

    @property
    def writes(self) -> list[bytes]:
        return [m for m in self.sent if decode(m).code == 3]


@contextlib.contextmanager
def plugged(cable: Cable) -> Iterator[mock.Mock]:
    with mock.patch("microban_control.port.open_serial", return_value=cable) as opened:
        yield opened


def goal(servo_id: int, ticks: int) -> bytes:
    return packet(servo_id, 3, b"\x2a" + ticks.to_bytes(2, "little"))


class GateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.time = 0.0
        self.cable = Cable()
        patch = plugged(self.cable)
        patch.__enter__()
        self.addCleanup(patch.__exit__, None, None, None)

    def port(self, motion: MotionPermit | None = None) -> ServoPort:
        port = ServoPort("fake", motion=motion, clock=lambda: self.time)
        port.open()
        self.addCleanup(port.close)
        return port

    def refused(self, port: ServoPort, message: bytes, reason: str) -> None:
        before = len(self.cable.sent)
        with self.assertRaisesRegex(GateError, reason):
            port.exchange(message)
        self.assertEqual(len(self.cable.sent), before, "A refused message reached the cable")

    def test_read_only_allows_reads_and_torque_off(self) -> None:
        port = self.port()
        bus = ServoBus(port)
        self.assertTrue(port.read_only)
        self.assertFalse(bus.simulated)
        bus.ping(24)
        self.assertEqual(len(bus.read(24, 56, 15).data), 15)
        self.refused(port, goal(24, 2048), "read-only")
        bus.torque_off(24)
        self.assertEqual(len(self.cable.writes), 1)

    def test_everything_unlisted_is_refused_even_with_a_permit(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        ServoBus(port).read(24, 56, 2)
        broadcast = b"\xff\xff\xfe\x04\x03\x28\x00"
        broadcast += bytes((~sum(broadcast[2:]) & 255,))
        for name, message, reason in (
            ("change ID", packet(24, 3, b"\x05\x01"), "not on the list"),
            ("unlock settings", packet(24, 3, b"\x37\x00"), "not on the list"),
            ("torque on", packet(24, 3, b"\x28\x01"), "not on the list"),
            ("goal with time and speed", packet(24, 3, b"\x2a" + bytes(6)), "not on the list"),
            ("queued write", packet(24, 4, b"\x2a\x00\x08"), "not on the list"),
            ("factory reset", packet(24, 6), "not on the list"),
            ("group write", packet(24, 0x83, b"\x2a\x02"), "not on the list"),
            ("every servo", broadcast, "malformed or broadcast"),
            ("damaged", goal(24, 2048)[:-1] + b"\x00", "malformed or broadcast"),
            ("two messages", packet(24, 1) + goal(24, 2048), "malformed or broadcast"),
            ("empty", b"", "malformed or broadcast"),
        ):
            with self.subTest(name):
                self.refused(port, message, reason)

    def test_a_move_needs_name_fresh_reading_and_small_step(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        bus = ServoBus(port)
        self.refused(port, goal(24, 2048), "Read its position first")
        bus.read(25, 56, 2)
        self.refused(port, goal(25, 2048), "does not name it")
        bus.read(24, 62, 1)
        self.refused(port, goal(24, 2048), "Read its position first")
        bus.read(24, 56, 15)
        for ticks in (2048 + 58, 2048 - 58, 4095, 0, 5000):
            self.refused(port, goal(24, ticks), "The limit is 5 deg")
        for ticks in (2048 + 57, 2048 - 57):
            port.exchange(goal(24, ticks))
        self.time = 0.2
        port.exchange(goal(24, 2050))
        self.time = 0.21
        self.refused(port, goal(24, 2050), "0.210 s old")
        self.assertEqual(len(self.cable.writes), 3)

    def test_step_is_measured_from_the_last_reading_not_the_last_goal(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        ServoBus(port).read(24, 56, 2)
        port.exchange(goal(24, 2100))
        self.refused(port, goal(24, 2150), "The limit is 5 deg")

    def test_a_bad_reading_cancels_the_old_position(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        bus = ServoBus(port)
        bus.read(24, 56, 2)
        self.cable.wrong_id = 25
        with self.assertRaises(BusError):
            bus.read(24, 56, 2)
        self.cable.wrong_id = None
        self.refused(port, goal(24, 2048), "Read its position first")

    def test_late_reply_is_cleared(self) -> None:
        port = self.port()
        self.cable.waiting = packet(25, 0, b"\x01")
        self.assertEqual(ServoBus(port).read(24, 62, 1).data, b"\x78")

    def test_no_reply_is_a_timeout_and_is_sent_once(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        bus = ServoBus(port)
        bus.read(24, 56, 2)
        self.cable.mute = True
        with self.assertRaises(BusError) as caught:
            bus.goal(24, 2050)
        self.assertEqual(caught.exception.code, FaultCode.TIMEOUT)
        self.assertEqual(len(self.cable.writes), 1)
        self.assertTrue(port.is_open)

    def test_unplugged_cable_closes_until_reopened(self) -> None:
        for name in ("unplugged", "flush_fails"):
            with self.subTest(name):
                port = self.port()
                bus = ServoBus(port)
                setattr(self.cable, name, True)
                for _ in range(2):
                    with self.assertRaises(BusError) as caught:
                        bus.ping(24)
                    self.assertEqual(caught.exception.code, FaultCode.DISCONNECTED)
                    self.assertFalse(port.is_open)
                    setattr(self.cable, name, False)
                port.open()
                bus.ping(24)

    def test_scan_and_echo(self) -> None:
        port = self.port()
        self.assertEqual(port.scan(), (24, 25))
        self.assertEqual(self.cable.writes, [])
        self.cable.echo = True
        with self.assertRaisesRegex(BusError, "repeated our own message"):
            port.scan((24,))
        self.cable.echo = False
        self.cable.wrong_id = 9
        with self.assertRaisesRegex(BusError, "connect one at a time"):
            port.scan((24,))

    def test_close_sends_nothing_and_repeats_safely(self) -> None:
        port = self.port(MotionPermit(frozenset({24})))
        with self.assertRaisesRegex(RuntimeError, "already open"):
            port.open()
        port.close()
        port.close()
        self.assertEqual((self.cable.sent, self.cable.closes), ([], 1))

    def test_invalid_settings(self) -> None:
        for ids in (frozenset[int](), frozenset({254}), frozenset({-1})):
            with self.assertRaises(ValueError):
                MotionPermit(ids)
        for step in (0.0, -1.0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                MotionPermit(frozenset({1}), max_step_deg=step)
        with self.assertRaises(ValueError):
            ServoPort(" ")

    def test_missing_serial_package_is_explained(self) -> None:
        with mock.patch.dict("sys.modules", {"serial": None}):
            with self.assertRaisesRegex(ImportError, r"\[serial\]"):
                open_serial("fake", 1_000_000, 0.02)


class ConnectTests(unittest.TestCase):
    def test_same_definition_simulated_and_real(self) -> None:
        cable = Cable()
        with plugged(cable) as opened:
            with connect([KNEE]) as rig:
                self.assertTrue(rig.simulated)
                rig["knee"].move_to_position(30)
                rig.wait(1)
                self.assertAlmostEqual(rig["knee"].poll().position_deg, 30, delta=0.1)
            opened.assert_not_called()

            with connect([KNEE, ANKLE], Hardware(ServoLink("fake"))) as rig:
                self.assertFalse(rig.simulated)
                self.assertEqual(cable.sent, [], "Connecting must not send anything")
                self.assertEqual(rig["knee"].poll().voltage_v, 12)
                with self.assertRaises(GateError):
                    rig["knee"].move_to_position(1)
                self.assertEqual(rig["knee"].faults, ())
            opened.assert_called_once_with("fake", 1_000_000, 0.02)
        self.assertEqual((cable.writes, cable.closes), ([], 1))

    def test_permitted_move_keeps_joint_limits_and_stops_on_exit(self) -> None:
        cable = Cable()
        link = ServoLink("fake", motion=MotionPermit(frozenset({24}), max_step_deg=60))
        with plugged(cable), self.assertRaisesRegex(ValueError, "my mistake"):
            with connect([KNEE, ANKLE], Hardware(link)) as rig:
                rig["knee"].poll()
                with self.assertRaises(CommandRejected):
                    rig["knee"].move_to_position(50)
                rig["knee"].move_to_position(4)
                raise ValueError("my mistake")
        self.assertEqual([decode(m).servo_id for m in cable.writes], [24, 24])
        self.assertEqual(decode(cable.writes[-1]).data, b"\x28\x00")
        self.assertFalse(cable.chip.servos[24].enabled)
        self.assertEqual(cable.closes, 1)

    def test_unconfirmed_stop_is_reported(self) -> None:
        cable = Cable()
        link = ServoLink("fake", motion=MotionPermit(frozenset({24, 25})))
        with plugged(cable), self.assertLogs("microban_control.hardware", "ERROR") as logs:
            with self.assertRaisesRegex(RuntimeError, "did not confirm the stop"):
                with connect([KNEE, ANKLE], Hardware(link)):
                    cable.mute = True
        self.assertEqual(len(logs.records), 2, "Try every servo even if one fails")
        self.assertEqual(cable.closes, 1)

    def test_bad_setups_never_open_the_port(self) -> None:
        stranger = ServoLink("fake", motion=MotionPermit(frozenset({1})))
        with plugged(Cable()) as opened:
            for configs, link in (
                ([], ServoLink("fake")),
                ([KNEE, KNEE], ServoLink("fake")),
                ([KNEE, ServoConfig(1, name="knee")], ServoLink("fake")),
                ([KNEE], stranger),
            ):
                with self.assertRaises(ValueError):
                    with connect(configs, Hardware(link)):
                        self.fail("Should not connect")
            opened.assert_not_called()


class ReadToolTests(unittest.TestCase):
    def run_tool(self, cable: Cable, *args: str) -> tuple[int, str]:
        output = io.StringIO()
        with plugged(cable), contextlib.redirect_stdout(output):
            code = read_servo.main(["--port", "fake", *args])
        self.assertEqual(cable.writes, [], "The read tool must never write")
        return code, output.getvalue()

    def test_scan_and_read(self) -> None:
        self.assertEqual(self.run_tool(Cable(), "--scan"), (0, "Servos that answered: 24, 25\n"))
        cable = Cable(1)
        cable.chip.servos[1].ticks = 100
        code, text = self.run_tool(cable, "--id", "1", "--seconds", "0.06", "--hz", "50")
        self.assertEqual(code, 0)
        self.assertIn("tick  100  -171.21 deg  12.0 V", text)
        self.assertIn("3 of 3 readings succeeded", text)
        self.assertNotIn("out_of_range", text)

    def test_silence_and_unplugging_fail_clearly(self) -> None:
        cable = Cable(1)
        cable.mute = True
        code, text = self.run_tool(cable, "--scan")
        self.assertEqual(code, 1)
        self.assertIn("No servo answered", text)
        code, text = self.run_tool(cable, "--id", "1", "--seconds", "0.04", "--hz", "50")
        self.assertEqual(code, 1)
        self.assertIn("0 of 2 readings succeeded", text)
        cable.mute, cable.unplugged = False, True
        code, text = self.run_tool(cable, "--id", "1", "--seconds", "3600", "--hz", "50")
        self.assertEqual((code, text.count("no reading")), (1, 1))


if __name__ == "__main__":
    unittest.main()
