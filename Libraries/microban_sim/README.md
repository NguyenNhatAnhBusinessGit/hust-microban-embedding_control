# MuJoCo at home

[Run the workspace](../../README.md#run-the-controller-against-mujoco) · [Two-day lab](LAB.md) · [Low-level example](../../Workspace/Examples/mujoco_loop.py)

The desktop extra is optional. The normal launch imports no native physics modules. Install only the base project on the Pi. This repository currently supplies simulation transports for the workspace. Physical servo communication requires its own driver and checks.

## Use the model directly

```python
from microban_sim import setup_mujoco

with setup_mujoco() as sim:
    model = sim.get_model()
    data = sim.get_data()
    joint = "R_J4_Knee_Pitch"
    sim.set_target_deg(joint, 15.0)
    sim.step(0.02)
    print(model.nu, data.time, sim.position_deg(joint))
    sim.stop(joint)
```

Use `setup_mujoco(model="path/to/model.xml", delay_ms=20)` with a trusted MJCF file or omit the path for the [bundled bench](mujoco/bench.xml). Each call creates independent state. `get_model()` and `get_data()` return native MuJoCo objects. Treat them as read-only while the controller owns the run. `step()` advances one physics step. A duration must be a positive whole multiple of the model timestep. At 0.5 ms, 0.02 s is 40 physics steps. The model and its meshes can be in a folder with any name. On Windows, only the file name of an `<include>` must use plain letters.

The position API takes joint degrees and returns signed degrees and degrees per second. The solver uses radians, seconds and N·m internally. Each controlled joint must be a named hinge with one bidirectional, unit-gear torque motor. The adapter resolves the actuator and state addresses by joint identity. It rejects position actuators to avoid applying two position controllers. The full model may have additional degrees of freedom. Unbound motors are passive.

Pass `calibrations={"R_J4_Knee_Pitch": CalibrationProfile(...)}` to give joints their own delay, gains, losses and backlash. Joints you leave out keep the losses in the MJCF and the session's `delay_ms`. See the [equations and units](../equations/CALIBRATION.md).

## Replay a saved run

```python
from microban_control import load_run
from microban_sim import replay_run

run = load_run("runs/RUN_ID")
result = replay_run(run)
print(result.angle_error_deg, result.gyro_error_rad_s)
print(result.angles_deg["R_J4_Knee_Pitch"].max_error)
result.save()
```

The simulator starts from the logged pose and receives every command and stop at its recorded time. Commands are rounded to encoder ticks as the servo driver does. Simulated angles are read through the same encoder at the time of each measurement. The measurements never correct the simulation. Errors are mean absolute differences.

| Rig | Robot | Needs |
| --- | --- | --- |
| `free` | V1 standing on the floor | All 12 joints. Also compares body rotation if the log has an IMU |
| `supported` | V1 hanging from a fixed pelvis | Any V1 joints. The others hold zero |
| `bench` | The two joints of [bench.xml](mujoco/bench.xml) | Right knee, left ankle roll or both |

MuJoCo runs record their rig. For any other log, pass `rig="free"` or `--rig free`. Each replay uses the calibration saved with the run. Pass `calibrations=config.calibrations` from a `BipedConfig` to try other values, or use `--config`, `--delay-ms` and `--backlash-deg` on the command line. `start_s`, `end_s`, `--start` and `--end` select part of the log.

`save()` and the command line write `traces.csv`, `replay.json` and `report.html` to a new folder under `runs/replays/`.

**For a real robot log** — Record all 12 servos and the IMU with `record_run(..., source="bench")` on one clock. Report the IMU in body axes, x forward, y left and z up. Start recording before the robot moves.

**Limits**

- The log has no body orientation. A free replay assumes the robot starts still, with both feet flat on the floor. It refuses to start while the robot is moving, with feet that are not parallel or with one foot raised.
- After the start, small errors in a free replay grow, especially near a fall. Compare parameter sets over the same window.
- Only the rotation rate is compared. Acceleration has sharp spikes at each foot contact.

## Simulated IMU

`sim.read_imu()` returns the acceleration in m/s² and the rotation rate in rad/s at the current time. It works on both full V1 rigs and on any model with a site named `imu`. Level and still, it reads +9.81 on z. Reading it never changes the motion.

The sensor sits where the CAD assembly places the GY-BNO085, at (−24.5, 51.5, 42.5) mm in the pelvis frame. The team still has to confirm that location. A different position changes the acceleration and leaves the rotation rate the same. The readings have no noise, bias or filtering. Workspace runs limit them to the range in `IMUProfile`.

Load the standing robot with `setup_mujoco(free_v1=True)`. Call `sim.place(pose_deg)` before the first step to start from another pose with its feet on the floor.

## Passive 3D viewer

To launch the [full V1 workspace](../../README.md#view-v1-in-3d) from a Python shell in the checkout root, run

```python
from microban_sim import open_interface

session = open_interface(seconds=30)
```

This returns a child process immediately. The child loads the current control system and runs live telemetry. Pass `workspace="path/to/embedding_control"` when starting elsewhere. Call it once outside your controller. Never spawn it in a system's `setup` or update callback.

If you already own a MuJoCo simulation with visual geometry, call `window = sim.open_viewer()` once. It returns immediately. The worker displays a copy of the latest completed physics state and owns its own model and data. There is no call to `sync()` in your control code. Optional `window.wait_ready()` is a startup barrier before a short run. Read `window.closed` or `window.shown_s` to check display status. The low-level API leaves pacing and stopping to your script. The workspace command paces the loop, watches for window closure and closes the viewer on shutdown.

`setup_mujoco()` loads the two-hinge fixture without visual geometry. `setup_mujoco(supported_v1=True)` loads the same [packaged V1 scene](mujoco/v1/assembled.xml) as `--viewer`. The engine fixes the pelvis only in memory and preserves parent-child collision filtering between the pelvis and hip yokes. The workspace drives the remaining ten hinges toward neutral and plots the two selected actuators. `mujoco.json` lists these holds, the support height and the joint statistics. For a different trusted V1 assembly, pass `--model path/to/assembled.xml` to `main.py --viewer` or `model=...` to the Python API. Keep its relative mesh folders intact.

The simulated knee uses a 1° arrival tolerance in both MuJoCo workspace modes. Its 30° step settles about 0.6° short under gravity. The two-second timeout, reported errors, joint limits and the default lightweight simulator's 0.5° tolerance are unchanged.

### Model provenance

The team's STS3215 V1 assembly includes 24 external STL files and 10 inline collision meshes. Packaging changed only the XML `meshdir` to `.`. The [manifest](mujoco/v1/manifest.json) records the original XML hash and the packaged file hashes. Run `python -m unittest tests.test_mujoco` to check the files and, with the extra installed, the supported pose and controller.

Reference design and model data from [Rhoban/microban](https://github.com/Rhoban/microban/tree/d0a128d180ecfce69eaaf31b295a0fce31280bfd), copyright © 2026 Marc Duclusaud. See the [upstream license and attribution](mujoco/v1/Rhoban-LICENSE). The V1 team adapted the lower body for STS3215 servos and revised the assembled inertias and foot collision geometry.

## Keep the same embedding code

```text
control.py  →  STS3215  →  acknowledged command  →  MuJoCoTransport
    ↑                                                      ↓
sampled  ←  next bus read  ←  virtual encoder  ←  MuJoCo physics
```

The [initializer](../../Workspace/Init/mujoco_bench.py) creates a physics session, supplies the alternate virtual transport to [robot.py](../../Workspace/Init/robot.py) and calls `bridge.sync_servo(motor)` once per motor before polling. The default joint name comes from the profile. For a custom name, pass `bridge.sync_servo(motor, "your_hinge")` instead. Match the direction and zero to the configuration and keep the servo limits inside the hinge range. Binding fails if they exceed it. Every servo, including any entry in `EXTRA_SERVOS`, needs a distinct matching hinge. The supplied XML has two.

For a standalone script, pass the bridge to `ServoBus`, pass `sim.now` as the servo clock, bind each servo, then call `bridge.advance(dt_s)` once after all commands and poll each motor for feedback. See [the runnable loop](../../Workspace/Examples/mujoco_loop.py). When using the workspace, `RobotRuntime` does that work. Do not call `sim.step()` or `bridge.advance()` inside workspace systems.

- At 50 Hz the existing controller stages joint targets. On successful commit, the driver sends a quantized target and emits `commanded`. A rejection never stages a physics target.
- On each 100 Hz tick the bridge checks all command acknowledgements, then advances the model once for the whole robot. A simulated stop discards pending delayed targets. The next read publishes position and speed through the existing `sampled` signal.
- The observer `sim.stepped` emits a typed `DriveSample` for each registered joint at the end of the interval. `time_s` marks the feedback time, `target_since_s` marks when the delayed target took effect, `torque_nm` is the last substep's effort and `clipped_ms` sums clipping in that interval. `command_deg`, `target_deg` and `effective_target_deg` hold the target as sent, after the delay and after backlash. Workspace runs save every sample of the commanded servos to `drives.csv`.
- The live plots and saved report use the same signals. Use `mujoco.json` for full-rate clipping totals, the first clipping time, engine version, primary XML hash and timing. Record external mesh and include revisions separately for a custom model.

## What the bench represents

The model uses V1 assembled link inertias, joint losses, axes and ranges. The original XML hash is in the scene. The right knee carries the shin and rigidly attached distal assembly. The left ankle roll carries its own foot on a different fixed support. There is no floating pelvis, floor contact or balance controller. The supplied scene is a dynamics fixture without visual meshes. The live window is the telemetry dashboard.

The assumed position loop uses the frozen V1 gains and the speed-dependent C018 torque cap. These estimates are uncalibrated. A delay postpones the target after a virtual acknowledgement. The bench has no body, so its IMU stays stationary. Ignore placeholder voltage, current, load and temperature values. A completed run can include torque clipping. Inspect the clipping graph even when there are zero reported faults.
