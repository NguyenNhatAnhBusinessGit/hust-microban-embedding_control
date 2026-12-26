"""Register plots once per run. The runtime closes graphs and device listeners."""

from operator import attrgetter

from microban_control import ServoState

from CoreService import RobotContext, RobotRuntime
from CoreService.timing import PARTS


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    runtime.on_ready.once(lambda robot: print("Ready", *(m.name for m in robot.motors)))
    runtime.on_shutdown.once(lambda robot: print(f"Shutdown at {robot.sim.now():.2f} s"))

    # A shared graph lets us compare the same quantity across all motors.
    speed = runtime.graphs.create_graph("Joint speed", unit="°/s")
    error = runtime.graphs.create_graph("Command error", unit="°")

    def record_error(sample: ServoState) -> None:
        # Feedback precedes the next command. Leave the uncommanded interval blank.
        if sample.target_deg is not None:
            error.add_value(
                sample.time_s, sample.target_deg - sample.position_deg, series=sample.device
            )

    for motor in ctx.motors:
        speed.plot(motor.sampled, lambda sample: sample.speed_deg_s, series=motor.name)
        motor.sampled.connect(record_error)
        motor.faulted.connect(print)
        motor.recovered.connect(print)
        motor.rejected.connect(print)

    if runtime.paced:
        # Real milliseconds. A tick has 1000 / frequency of them before the next is due.
        tick = runtime.graphs.create_graph("Tick time (real)", unit="ms")
        tick.plot(runtime.timed, lambda t: t.work_ms, series="whole tick")
        for part in PARTS:
            tick.plot(runtime.timed, attrgetter(f"{part}_ms"), series=part)
        late = runtime.graphs.create_graph("Tick started late by (real)", unit="ms")
        late.plot(runtime.timed, lambda t: t.late_ms)

    def display(dt_s: float) -> None:
        positions = [
            f"{m.name} {m.latest.position_deg:6.2f} deg" for m in ctx.motors if m.latest is not None
        ]
        print(f"{ctx.sim.now():5.2f} s  ", "   ".join(positions))

    runtime.connect_stepped(display, hz=2)
