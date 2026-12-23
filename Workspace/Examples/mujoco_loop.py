"""Low-level servo exercise. Run with python -m Workspace.Examples.mujoco_loop.

This standalone loop owns time. Never call advance() from a scheduled system.
The bridge listens to accepted commands. Poll reads back the simulated encoder.
"""

from microban_control import STS3215, V1_RIGHT_KNEE, ServoBus, ServoConfig
from microban_sim import MuJoCoTransport, setup_mujoco


def main() -> None:
    with setup_mujoco(delay_ms=20) as sim:
        model = sim.get_model()
        print(f"{model.nu} motors in model, {model.opt.timestep * 1000:g} ms physics step")
        bridge = MuJoCoTransport(sim, ids=(1,))
        knee = STS3215(
            ServoBus(bridge), ServoConfig(1, name="knee", profile=V1_RIGHT_KNEE), clock=sim.now
        )
        try:
            bridge.sync_servo(knee, "R_J4_Knee_Pitch")
            knee.commanded.connect(
                lambda cmd: print(f"{cmd.time_s:.2f}s sent {cmd.target_deg:g} deg")
            )
            knee.poll()
            for tick in range(50):
                if tick in (0, 25):
                    knee.move_to_position(15 if tick == 0 else 5)
                bridge.advance(0.02)
                sample = knee.poll()
                if tick % 5 == 4:
                    print(f"{sample.time_s:.2f}s measured {sample.position_deg:.2f} deg")
        finally:
            try:
                knee.stop()
            finally:
                bridge.close()
                knee.close()


if __name__ == "__main__":
    main()
