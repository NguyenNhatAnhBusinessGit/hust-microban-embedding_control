"""A finite, deterministic simulation with one clock and one owner of the bus."""

from __future__ import annotations

import json
import logging
import math
import time
from collections.abc import Callable
from contextlib import ExitStack
from importlib import import_module
from pathlib import Path
from pkgutil import iter_modules
from typing import TYPE_CHECKING

from microban_control import Graphs, LiveDashboard, Motion, record_run
from microban_signals import Signal

from .context import RobotContext
from .scheduler import Phase, Scheduler, Step, StepConnection

if TYPE_CHECKING:
    from microban_policy import Policy, PolicyController

_log = logging.getLogger(__name__)


class RobotRuntime:
    """Create one runtime per run. Register systems before start()."""

    def __init__(self, frequency: int = 100, *, simulation: bool = True) -> None:
        if not simulation:
            raise ValueError("Only offline simulation is available")
        self._scheduler = Scheduler(frequency)
        self._factory: Callable[[], RobotContext] | None = None
        self._systems: list[str] = []
        self._started = False
        self._accepting = False
        self._pending: dict[str, Motion] = {}
        self._stop_reason: str | None = None
        self.policy: Policy | None = None
        self.tick = 0
        self.folder: Path | None = None
        self.graphs = Graphs()
        self.on_ready = Signal[RobotContext]()
        self.stepped = Signal[float]()
        self.on_shutdown = Signal[RobotContext]()

    @property
    def frequency(self) -> int:
        return self._scheduler.frequency

    @property
    def stop_reason(self) -> str | None:
        return self._stop_reason

    def request_stop(self, reason: str = "Requested by system") -> None:
        if self._stop_reason is None:
            self._stop_reason = reason

    def _stopping(self) -> bool:
        return self._stop_reason is not None

    def load_init(self, factory: str | Callable[[], RobotContext]) -> None:
        """Use one explicit build() to prevent scripts racing to create a device."""
        if self._started or self._factory is not None:
            raise RuntimeError("Register one initializer before start")
        self._factory = import_module(factory).build if isinstance(factory, str) else factory

    def load_systems(self, package: str) -> None:
        """Public Python files in a trusted workspace load in name order."""
        if self._started:
            raise RuntimeError("Load systems before start")
        path = import_module(package).__path__
        names = sorted(
            f"{package}.{m.name}"
            for m in iter_modules(path)
            if not m.ispkg and not m.name.startswith("_")
        )
        if set(names).intersection(self._systems):
            raise ValueError("System already registered")
        self._systems.extend(names)

    def mount_policy(self, policy: Policy) -> None:
        """Let one policy command every joint. start() checks it against the robot."""
        if self._started or self.policy is not None:
            raise RuntimeError("Mount one policy before start")
        self.policy = policy

    def _connect_policy(self, ctx: RobotContext) -> PolicyController | None:
        if self.policy is None:
            return None
        from microban_policy import PolicyController

        controller = PolicyController(
            self.policy, ctx, frequency=self.frequency, graphs=self.graphs
        )
        self.connect_control(controller.update, hz=self.policy.spec.rate_hz)
        return controller

    def connect_safety(
        self, fn: Step, *, hz: int | None = None, priority: int = 0
    ) -> StepConnection:
        return self._scheduler.connect(Phase.SAFETY, fn, hz, priority)

    def connect_control(
        self, fn: Step, *, hz: int | None = None, priority: int = 0
    ) -> StepConnection:
        return self._scheduler.connect(Phase.CONTROL, fn, hz, priority)

    def connect_stepped(
        self, fn: Step, *, hz: int | None = None, priority: int = 0
    ) -> StepConnection:
        """Optional observers. Errors are logged separately from control failures."""
        return self._scheduler.connect(Phase.OBSERVE, fn, hz, priority)

    def _stage(self, command: Motion) -> None:
        if not self._accepting:
            raise RuntimeError("Send targets from connect_control callbacks only")
        if command.device in self._pending:
            raise RuntimeError(f"Two commands for {command.device} in one tick")
        self._pending[command.device] = command

    def _run_ticks(
        self,
        ctx: RobotContext,
        ticks: int,
        commits: dict[str, Callable[[Motion], None]],
        *,
        paced: bool,
    ) -> None:
        dt = 1 / self.frequency
        start = time.monotonic()
        for index in range(ticks):
            self.tick = index
            if self._stopping():
                return
            ctx.read()
            ctx.check_health()
            if index == 0 and not self._stopping():
                self.on_ready.fire(ctx)
            self._scheduler.dispatch(Phase.SAFETY, index, self._stopping)
            self._pending.clear()
            self._accepting = True
            try:
                self._scheduler.dispatch(Phase.CONTROL, index, self._stopping)
            finally:
                self._accepting = False

            # No target is sent until every controller has produced a valid command.
            ctx.check_health()
            for motor in ctx.motors:
                if self._stopping():
                    return
                if motor.name in self._pending:
                    commits[motor.name](self._pending[motor.name])
            self._scheduler.dispatch(Phase.OBSERVE, index, self._stopping)
            if not self._stopping():
                self.stepped.fire(dt)
            if self._stopping():
                return
            ctx.sim.advance(dt)
            if paced:
                # Match wall time for viewing without changing the simulated dt.
                remaining = start + (index + 1) * dt - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
        self.tick = ticks
        ctx.read()
        ctx.check_health()

    def _shutdown(self, ctx: RobotContext) -> None:
        # Attempt each stop independently, even if another motor is offline.
        errors: list[Exception] = []
        for motor in ctx.motors:
            try:
                motor.stop()
            except Exception as exc:
                errors.append(exc)
                _log.exception("Stop failed for %s", motor.name)
        self.on_shutdown.fire(ctx)
        for device in ctx.devices:
            device.close()
        if errors:
            raise RuntimeError("One or more simulated stops failed") from errors[0]

    def start(
        self,
        seconds: float = 5.0,
        *,
        root: Path = Path("runs"),
        label: str = "Workspace control",
        live: LiveDashboard | None = None,
    ) -> Path:
        if self._started or self._factory is None:
            raise RuntimeError("Call load_init once and start a fresh runtime")
        frames = seconds * self.frequency
        if not math.isfinite(frames) or round(frames) < 1 or abs(frames - round(frames)) > 1e-8:
            raise ValueError("Choose a positive whole number of master ticks")
        self._started = True
        ctx: RobotContext | None = None
        try:
            ctx = self._factory()
            controller = self._connect_policy(ctx)
            with record_run(
                *ctx.devices,
                graphs=self.graphs,
                live=live,
                root=root,
                label=label,
                step_s=1 / self.frequency,
                parameters={"frequency_hz": self.frequency, "seconds": seconds},
            ) as folder:
                self.folder = folder
                with ExitStack() as stack:
                    commits = {
                        m.name: stack.enter_context(m.scheduled(self._stage)) for m in ctx.motors
                    }
                    failed = False
                    try:
                        for module in self._systems:
                            import_module(module).setup(ctx, self)
                        self._run_ticks(ctx, round(frames), commits, paced=live is not None)
                    except BaseException:
                        failed = True
                        raise
                    finally:
                        self._pending.clear()
                        try:
                            self._shutdown(ctx)
                        except Exception:
                            if not failed:
                                raise
                            _log.exception("Additional shutdown failure")
                        finally:
                            info = {
                                "systems": self._systems,
                                "schedule": self._scheduler.describe(),
                                "elapsed_s": ctx.sim.now(),
                                "stop_reason": self.stop_reason,
                            }
                            if controller is not None:
                                info["policy"] = controller.summary()
                            with (folder / "runtime.json").open("x", encoding="utf-8") as out:
                                json.dump(info, out, indent=2)
            return folder
        finally:
            self.graphs.close()
            if ctx is not None:
                for device in ctx.devices:
                    if not device.closed:
                        device.close()
            self._scheduler.close()
            self.on_ready.destroy()
            self.stepped.destroy()
            self.on_shutdown.destroy()
