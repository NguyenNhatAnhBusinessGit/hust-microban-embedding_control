"""Start here. F5 runs this script together with the other systems."""

from CoreService import RobotContext, RobotRuntime

KNEE_GOAL_DEG = 30.0
ANKLE_GOAL_DEG = 10.0


class JointStepController:
    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
        # Write your control law here. Return the next absolute joint angle in degrees.
        return goal_deg

    def reset(self) -> None:
        # Clear any controller memory you add.
        pass


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    if ctx.body is not None:
        return  # The opt-in biped controller owns all 12 joints.
    knee = JointStepController()
    ankle = JointStepController()

    def update(dt_s: float) -> None:
        ctx.knee.step_control(knee, goal_deg=KNEE_GOAL_DEG, dt_s=dt_s)
        ctx.ankle.step_control(ankle, goal_deg=ANKLE_GOAL_DEG, dt_s=dt_s)

    runtime.connect_control(update, hz=50)


if __name__ == "__main__":
    # Direct Play in the editor starts a separate session. Normal discovery only
    # registers setup() and never launches a second runtime.
    from pathlib import Path

    from microban_sim import open_interface

    open_interface(workspace=Path(__file__).resolve().parents[2])
