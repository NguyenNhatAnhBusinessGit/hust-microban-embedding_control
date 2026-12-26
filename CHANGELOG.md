# Update log

## Unreleased

- [Requirements for an Isaac Lab export](Libraries/microban_policy/ISAAC_LAB.md): joints, observations, action and rate.
- `python -m tools.one_servo` is the [smallest policy example](Libraries/README.md#run-a-policy), with one simulated servo.
- `python -m tools.run_on_pi --policy FOLDER` sends a policy to the Pi, times it there with a live page on your PC and [copies the report back](README.md#try-a-policy-on-the-pi).
- `python -m tools.time_servos --port PORT` measures real servo messages without moving anything. It has only been tested on a fake cable.
- The live page receives only new readings and reconnects after a short network drop. Watching a policy on a Pi 5 used to make a quarter of the ticks miss their deadline. Now none do.
- `python -m tools.benchmark` measures whether a computer keeps up the control rate, with or without a policy. See [the guide](README.md#measure-control-timing). Real-time runs also plot the time spent in each part of a tick.
- `main.py --no-physics` runs all 12 joints without MuJoCo, such as on the Pi.
- Real-time runs no longer freeze for up to 50 ms on a Pi 5. Python's garbage collector is paused while the ticks run. The event log is also written by a background thread, so a slow SD card does not hold up control.
- `main.py --policy policies/dummy_v1` drives all 12 joints with a [policy exported by Isaac Lab 3.x](Libraries/README.md#run-a-policy). It needs `python -m pip install -e ".[policy]"` once after pulling. The bundled dummy holds a pose and cannot balance. No real Isaac Lab export has been tried yet.
- `track_position()` follows a stream of targets without the arrival deadline of `move_to_position()`. While it is in use a joint may be measured up to 3° past its limit before that counts as a fault. Targets still never pass the limit.
- [`connect()`](Libraries/README.md#connect-a-real-servo) opens the same servo definitions in simulation or on a real USB adapter. A real port is read-only by default. Movement needs a `MotionPermit` that names each servo, a reading at most 0.2 s old and a step of 5° or less. Tested only on a fake cable so far.
- `python tools/read_servo.py --port PORT --scan` lists the servos that answer. `--id 1` shows one servo's position, voltage, current and temperature. It cannot move a servo. Real ports need `python -m pip install -e ".[serial]"`.
- V1 and custom models now load on Windows from a folder with accents or other special letters, such as `Đồ án robot`. Before, MuJoCo stopped with `Error opening file`. The loaded model is identical. No reinstall is needed after pulling.

## 0.8.0 · 2026-12-24 · Replay and simulated IMU

- `python -m tools.replay runs/RUN_ID` sends a saved run's commands to MuJoCo again at their recorded times. It reports the error of every joint and of the body rotation rate, with a [report](README.md#replay-a-saved-run) that overlays both motions. The original run is never changed. Use `replay_run` from Python.
- `main.py --free-pelvis` lets V1 stand on the floor under control of all 12 joints. The report plots the body's rotation rate and acceleration.
- The full V1 in MuJoCo has an ideal IMU at the position in the CAD assembly. The team has not confirmed that position. Readings saturate at the sensor's range, so an impact does not end a run.
- The CMA-ES search and its combined score are not included.

## 0.7.0 · 2026-12-24 · Biped assembly and calibration profiles

- **After pulling**, run the Start V1 file with `--install-only` or repeat `python -m pip install -e ".[mujoco]"` once. The new `parts`, `assemblies` and `equations` packages need to be registered in an existing `.venv`.
- `main.py --biped` drives all 12 joints of supported V1. `Hip`, `Knee` and `Ankle` have their own commands and share the servos held by `BipedalRigidBody`. A rejected axis cancels the whole tick.
- Each joint has a [calibration profile](Libraries/equations/CALIBRATION.md) with command delay, position gains, damping, friction and backlash. Set them in the [default configuration](Workspace/Dictionaires/default_bipedal_configurations.json) or try `--delay-ms` and `--backlash-deg`. The defaults are unmeasured.
- `BipedConfig` converts to and from 4 or 49 search parameters in preparation for CMA-ES. The optimizer is not included.
- Every run is labelled `simulation`, `synthetic` or `bench` for real hardware. Virtual servos are labelled automatically. Recording over any other connection needs an explicit `source`, and `JointTrace` now requires one.
- [`load_run`](Libraries/README.md#load-a-saved-run) reads a saved run back into typed commands, samples and events, including runs cut off by a crash.
- MuJoCo runs now save `drives.csv` and plot the target after backlash and the requested torque. Existing two-joint results are unchanged.
- Binding a servo whose limits exceed the MJCF joint range now fails at startup.

## 0.6.1 · 2026-12-23 · Desktop setup

- Double-click [Start V1.cmd](Start%20V1.cmd) on Windows or [Start V1.command](Start%20V1.command) on macOS. Both [shortcuts](README.md#start-with-one-double-click) prepare a local Python environment, install all project extras and verify the bundled V1 model before launch.
- Subsequent launches reuse the environment offline. Pass `--install-only` to refresh dependencies without opening the viewer.
- Mac viewer launches use `mjpython`. The VS Code launch and test configurations now include macOS paths.

## 0.6.0 · 2026-12-23 · Full V1 viewer and live telemetry

- Running `Workspace/Systems/control.py` directly or calling `microban_sim.open_interface()` launches a separate 3D session and live telemetry. `main.py --viewer` stays attached to the run.
- The [home setup](README.md#view-v1-in-3d) now works from one checkout. The packaged V1 scene includes 12 actuators, 24 STL files, 10 embedded meshes, source credits and checksums. The base install still needs no MuJoCo runtime.
- `sim.open_viewer()` mirrors the latest completed pose on a separate display thread. In the starter session the pelvis is supported, the right knee and left ankle follow commands and the other ten joints target neutral. Closing the 3D window finishes the run and saves the report.
- The simulated V1 knee uses the lab's 1° arrival criterion under gravity. The reported tracking error stays visible. Metadata records the support height and the joints held at zero.

## 0.5.0 · 2026-12-23 · Optional MuJoCo bench

- Run the existing controller with `python main.py --mujoco --live`. The default launch and base installation stay independent of the native engine.
- Use [microban_sim](Libraries/microban_sim/README.md) for MJCF loading, named joint targets, native model and data access, stepping and the STS3215 signal bridge.
- Compare a delayed target, modeled torque and clipping duration in the existing dashboard. Each physics run saves `mujoco.json` with its model hash, timing, gains and clipping totals.
- Start with the [standalone example](Workspace/Examples/mujoco_loop.py) or the [two-day home exercise](Libraries/microban_sim/LAB.md).

The bundled scene contains two supported joints. All results are simulated. Physical communication, electrical behavior and whole-body balance remain outside this example.

## Earlier · Signal graphs and live telemetry

- Added per-run graph registration, timestamped series, a shared cursor, live viewing and saved reports.
- Added registration of extra virtual STS3215 devices through `EXTRA_SERVOS`.
