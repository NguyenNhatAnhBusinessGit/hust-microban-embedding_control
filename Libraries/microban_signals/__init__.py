"""Typed local signals inspired by LemonSignal. Use on one thread / event loop."""

from __future__ import annotations

import asyncio
import logging
from collections.abc import Callable
from types import TracebackType
from typing import Generic, TypeVar

T = TypeVar("T")
U = TypeVar("U")
_log = logging.getLogger(__name__)


class SignalClosed(RuntimeError):
    """The signal was destroyed or a pending wait was disconnected."""


class _Registry(Generic[T]):
    def __init__(self) -> None:
        self.listeners: dict[Connection[T], Callable[[T], None]] = {}
        self.destroyed = False

    def check_open(self) -> None:
        if self.destroyed:
            raise SignalClosed("Signal was destroyed")


class Connection(Generic[T]):
    """Keep this handle to disconnect temporarily or use it as a context manager."""

    def __init__(self, owner: _Registry[T], callback: Callable[[T], None], once: bool) -> None:
        self._owner = owner
        self._callback = callback
        self._once = once

    @property
    def connected(self) -> bool:
        return self in self._owner.listeners

    def disconnect(self) -> None:
        self._owner.listeners.pop(self, None)

    def reconnect(self) -> None:
        self._owner.check_open()
        if not self.connected:
            # Each registration gets a fresh bound method, even on reconnect.
            self._owner.listeners[self] = self._deliver

    def _deliver(self, value: T) -> None:
        if self._once:
            self.disconnect()
        self._callback(value)

    def __enter__(self) -> Connection[T]:
        self.reconnect()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.disconnect()


class Signal(Generic[T]):
    """One payload per fire. Callbacks run newest first. Exceptions go to logging."""

    def __init__(self) -> None:
        self._registry = _Registry[T]()
        self._waiters: set[asyncio.Future[T]] = set()
        self._source: Connection[T] | None = None

    @staticmethod
    def wrap(source: Signal[U]) -> Signal[U]:
        result = Signal[U]()
        result._source = source.connect(result.fire)
        return result

    @property
    def destroyed(self) -> bool:
        return self._registry.destroyed

    @property
    def listener_count(self) -> int:
        return len(self._registry.listeners)

    def _add(self, fn: Callable[[T], None], once: bool) -> Connection[T]:
        if not callable(fn):
            raise TypeError("Pass a callback")
        conn = Connection(self._registry, fn, once)
        conn.reconnect()
        return conn

    def connect(
        self, fn: Callable[[T], None], *, where: Callable[[T], bool] | None = None
    ) -> Connection[T]:
        """Subscribe to all matching events, including consecutive matches."""
        if where is None:
            return self._add(fn, False)
        if not callable(fn) or not callable(where):
            raise TypeError("Expected a callback and a predicate")

        def filtered(value: T) -> None:
            if where(value):
                fn(value)

        return self._add(filtered, False)

    def once(self, fn: Callable[[T], None]) -> Connection[T]:
        return self._add(fn, True)

    def when(self, predicate: Callable[[T], bool], fn: Callable[[T], None]) -> Connection[T]:
        """Run on a false-to-true edge, including a first matching sample."""
        was_true = False

        def observe(value: T) -> None:
            nonlocal was_true
            previous, was_true = was_true, predicate(value)
            if was_true and not previous:
                fn(value)

        return self.connect(observe)

    def fire(self, value: T) -> None:
        self._registry.check_open()
        # A new subscription, including a reconnect, only sees subsequent fires.
        for conn, deliver in reversed(tuple(self._registry.listeners.items())):
            if self._registry.listeners.get(conn) is not deliver:
                continue
            try:
                deliver(value)
            except Exception:
                _log.exception("Signal listener failed")

    async def wait(self, timeout: float | None = None) -> T:
        """Await the next payload, releasing the connection on timeout/cancellation."""
        self._registry.check_open()
        future: asyncio.Future[T] = asyncio.get_running_loop().create_future()

        def resolve(value: T) -> None:
            if not future.done():
                future.set_result(value)

        conn = self.once(resolve)
        self._waiters.add(future)
        try:
            return await asyncio.wait_for(future, timeout)
        finally:
            conn.disconnect()
            self._waiters.discard(future)

    def disconnect_all(self) -> None:
        self._registry.listeners.clear()
        for waiter in self._waiters:
            if not waiter.done():
                waiter.set_exception(SignalClosed("Pending wait disconnected"))
        self._waiters.clear()

    def destroy(self) -> None:
        if self._source is not None:
            self._source.disconnect()
            self._source = None
        self._registry.destroyed = True
        self.disconnect_all()
