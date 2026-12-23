# Update log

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
