import asyncio
import unittest

from microban_signals import Signal, SignalClosed


class SignalTests(unittest.TestCase):
    def test_nested_once_and_reconnect(self) -> None:
        s = Signal[int]()
        seen: list[int] = []

        def nested(n: int) -> None:
            seen.append(n)
            s.fire(n + 1)

        c = s.once(nested)
        s.fire(1)
        self.assertFalse(c.connected)
        c.reconnect()
        c.reconnect()
        s.fire(9)
        self.assertEqual(seen, [1, 9])

    def test_reconnection_waits_for_next_snapshot(self) -> None:
        s = Signal[str]()
        seen: list[str] = []
        a = s.connect(seen.append)

        def replace(value: str) -> None:
            a.disconnect()
            a.reconnect()
            seen.append("first")

        s.once(replace)
        s.fire("ignored")
        s.fire("second")
        self.assertEqual(seen, ["first", "second"])
        s.disconnect_all()
        self.assertFalse(a.connected)
        with a:
            self.assertTrue(a.connected)
        self.assertFalse(a.connected)

    def test_wrap_and_destroy(self) -> None:
        source = Signal[int]()
        follow = Signal.wrap(source)
        values: list[int] = []
        c = follow.connect(values.append)
        source.fire(1)
        follow.fire(2)
        follow.destroy()
        follow.destroy()
        self.assertEqual(source.listener_count, 0)
        with self.assertRaises(SignalClosed):
            c.reconnect()
        with self.assertRaises(SignalClosed):
            follow.fire(3)
        self.assertEqual(values, [1, 2])

    def test_edge_and_isolated_failure(self) -> None:
        s = Signal[int]()
        values: list[int] = []
        s.when(lambda n: n > 2, values.append)

        def broken(n: int) -> None:
            raise RuntimeError("listener failed")

        s.once(broken)
        with self.assertLogs("microban_signals", "ERROR"):
            for n in (3, 4, 2, 5):
                s.fire(n)
        self.assertEqual(values, [3, 5])


class WaitTests(unittest.IsolatedAsyncioTestCase):
    async def test_resolve_and_timeout(self) -> None:
        s = Signal[int]()
        task = asyncio.create_task(s.wait(timeout=1))
        await asyncio.sleep(0)
        s.fire(2)
        self.assertEqual(await task, 2)
        with self.assertRaises(asyncio.TimeoutError):
            await s.wait(timeout=0)
        self.assertEqual(s.listener_count, 0)

    async def test_cancel_and_destroy(self) -> None:
        s = Signal[int]()
        task = asyncio.create_task(s.wait())
        await asyncio.sleep(0)
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        self.assertEqual(s.listener_count, 0)
        task = asyncio.create_task(s.wait())
        await asyncio.sleep(0)
        s.destroy()
        with self.assertRaises(SignalClosed):
            await task
