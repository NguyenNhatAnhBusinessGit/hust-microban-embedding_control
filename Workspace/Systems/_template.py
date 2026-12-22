"""Display the knee's cached angle at 10 Hz. Copy beside this file as balance.py.

The runtime calls setup once, sends RobotContext on ready and ends the scheduled
callback at shutdown. F5 skips files starting with an underscore. When copying,
describe your object's owner, units, signal payloads and cleanup here.
"""

from CoreService import RobotContext, RobotRuntime


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    # Keep per-run state here. Every system receives the same robot.
    runtime.on_ready.once(lambda robot: print("Listening to", robot.knee.name))

    def update(dt_s: float) -> None:
        sample = ctx.knee.latest
        if sample is not None:
            print(f"{sample.time_s:.2f} s  {sample.position_deg:.2f} deg  dt={dt_s:.3f}")

    runtime.connect_stepped(update, hz=10)  # Omit hz to run every tick.

    # For mandatory checks, use runtime.connect_safety(check).
    # Call runtime.request_stop("reason") to cancel pending commands.
    # For motion, use runtime.connect_control(update, hz=50) instead.
    # Each joint has one writer per tick. See control.py.
