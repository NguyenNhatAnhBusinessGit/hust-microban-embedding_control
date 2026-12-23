# Update log

## 0.5.0 · 2026-12-23 · Optional MuJoCo bench

- Run the existing controller with `python main.py --mujoco --live`. The default launch and base installation stay independent of the native engine.
- Use [microban_sim](Libraries/microban_sim/README.md) for MJCF loading, named joint targets, native model and data access, stepping and the STS3215 signal bridge.
- Compare a delayed target, modeled torque and clipping duration in the existing dashboard. Each physics run saves `mujoco.json` with its model hash, timing, gains and clipping totals.
- Start with the [standalone example](Workspace/Examples/mujoco_loop.py) or the [two-day home exercise](Libraries/microban_sim/LAB.md).

The bundled scene contains two supported joints. All results are simulated. Physical communication, electrical behavior and whole-body balance remain outside this example.

## Earlier · Signal graphs and live telemetry

- Added per-run graph registration, timestamped series, a shared cursor, live viewing and saved reports.
- Added registration of extra virtual STS3215 devices through `EXTRA_SERVOS`.
