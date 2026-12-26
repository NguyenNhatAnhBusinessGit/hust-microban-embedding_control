"""Supported V1 exercise. Only --biped activates this 50 Hz joint writer.

RobotRuntime supplies simulation time, commits all commands and stops the motors.
Edit this callback or replace it with your own policy. No writes from observers.
"""

from math import sin, tau

from CoreService import RobotContext, RobotRuntime


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    body = ctx.body
    if body is None or runtime.policy is not None:
        return  # A mounted policy commands all 12 joints instead.

    def control(dt_s: float) -> None:
        wave = sin(tau * ctx.sim.now() / 2)
        for leg, sign in ((body.right, 1), (body.left, -1)):
            bend = 16 + sign * 6 * wave
            leg.hip.set_pose(yaw_deg=sign * 2 * wave, roll_deg=sign * 2 * wave, pitch_deg=-bend / 2)
            leg.knee.flex(bend)
            leg.ankle.set_pose(pitch_deg=-bend / 2, roll_deg=-sign * 2 * wave)

    runtime.connect_control(control, hz=50)
