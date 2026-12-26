"""Read one simulated servo, ask a policy and move the servo. Nothing real moves.

    python -m tools.one_servo

The policy always expects 12 joints. Only the knee is a servo here, the rest are fixed.
"""

from math import degrees, radians
from pathlib import Path

from microban_control import ServoConfig, connect
from microban_policy import Policy, PolicyInput

ROOT = Path(__file__).resolve().parents[1]
KNEE = "R_J4_Knee_Pitch"


def main() -> None:
    # 1. Set up the policy and one servo
    policy = Policy.load(ROOT / "policies" / "dummy_v1")
    pose = dict(policy.start_pose or {})  # the 11 joints we don't have
    speed = dict.fromkeys(policy.spec.joints, 0.0)
    dt = 1 / policy.spec.rate_hz  # 50 times per second

    with connect([ServoConfig(24, name=KNEE)]) as rig:  # simulated
        knee = rig[KNEE]
        for tick in range(100):  # 2 seconds
            # 2. Read the servo
            now = knee.poll()
            pose[KNEE] = radians(now.position_deg)
            speed[KNEE] = radians(now.speed_deg_s)

            # 3. Ask the policy
            target = policy.step(
                PolicyInput(
                    joint_pos=pose,
                    joint_vel=speed,
                    orientation_xyzw=(0, 0, 0, 1),  # upright, no IMU yet
                    gyro_rad_s=(0, 0, 0),
                )
            )

            # 4. Move the servo, at most 2 degrees at a time
            goal = degrees(target[KNEE])
            step = max(-2, min(2, goal - now.position_deg))
            knee.track_position(now.position_deg + step)

            if tick % 10 == 0:
                print(f"measured {now.position_deg:6.2f}   policy wants {goal:6.2f}")
            rig.wait(dt)


if __name__ == "__main__":
    main()
