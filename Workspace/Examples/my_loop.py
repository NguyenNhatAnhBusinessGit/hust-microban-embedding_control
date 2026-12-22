"""Offline controller exercise. Edit MyController.step, then compare two runs."""

from pathlib import Path

from microban_control import (
    STS3215,
    V1_LEFT_ANKLE,
    V1_RIGHT_KNEE,
    ServoBus,
    ServoConfig,
    SimTransport,
    record_run,
)


class MyController:
    def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
        # Your control law goes here. Return the next absolute joint angle in degrees.
        return goal_deg

    def reset(self) -> None:
        pass


def main() -> None:
    sim = SimTransport()
    bus = ServoBus(sim)
    knee = STS3215(bus, ServoConfig(1, name="knee", profile=V1_RIGHT_KNEE), clock=sim.now)
    ankle = STS3215(
        bus, ServoConfig(2, name="ankle", direction=-1, profile=V1_LEFT_ANKLE), clock=sim.now
    )
    knee_loop, ankle_loop = MyController(), MyController()
    dt = 0.02
    knee_goal, ankle_goal = 30.0, 10.0
    for motor in (knee, ankle):
        motor.faulted.connect(print)
        motor.recovered.connect(print)
        motor.rejected.connect(print)

    with record_run(
        knee,
        ankle,
        root=Path(__file__).resolve().parents[2] / "runs",
        label="Two-servo control loop",
        step_s=dt,
        parameters={"knee_goal_deg": knee_goal, "ankle_goal_deg": ankle_goal},
    ) as folder:
        print("Recording in", folder)
        try:
            for _ in range(100):
                knee.step_control(knee_loop, goal_deg=knee_goal, dt_s=dt)
                ankle.step_control(ankle_loop, goal_deg=ankle_goal, dt_s=dt)
                sim.advance(dt)
            # Sample the result of the final command, without commanding another step.
            print("Final angles (deg)", knee.poll().position_deg, ankle.poll().position_deg)
        finally:
            for motor in (knee, ankle):
                motor.stop()
                motor.close()

    print("Open", folder / "report.html")


if __name__ == "__main__":
    main()
