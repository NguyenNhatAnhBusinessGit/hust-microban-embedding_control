"""Read cached measurements. Full-rate logs are saved automatically."""

from CoreService import RobotContext, RobotRuntime


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    runtime.on_ready.once(lambda robot: print("Ready", robot.knee.name, robot.ankle.name))
    runtime.on_shutdown.once(lambda robot: print(f"Shutdown at {robot.sim.now():.2f} s"))
    for motor in ctx.motors:
        motor.faulted.connect(print)
        motor.recovered.connect(print)
        motor.rejected.connect(print)

    def display(dt_s: float) -> None:
        knee, ankle = ctx.knee.latest, ctx.ankle.latest
        if knee and ankle:
            print(
                f"{knee.time_s:5.2f} s   knee {knee.position_deg:6.2f} deg   ankle {ankle.position_deg:6.2f} deg"
            )

    runtime.connect_stepped(display, hz=2)
