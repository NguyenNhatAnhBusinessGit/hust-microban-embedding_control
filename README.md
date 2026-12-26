# embedding_control

Run a simulated knee and ankle from Python. Watch the goal, command and measured angle in a browser as the control loop runs. You can do the whole exercise offline without a motor or a simulator account.

## Start with one double-click

Pull `main` or download and extract the [project ZIP](https://github.com/NguyenNhatAnhBusinessGit/hust-microban-embedding_control/archive/refs/heads/main.zip). Open the folder containing `main.py`. Double-click the file for your computer.

| Computer | Open this file |
| --- | --- |
| Windows x64 | [Start V1.cmd](Start%20V1.cmd) |
| Mac with Apple silicon or Intel | [Start V1.command](Start%20V1.command) |

**First launch** needs internet. The shortcut creates or reuses this checkout's `.venv`, installs MuJoCo, serial support and the development tools, checks the 12 actuators and 34 meshes, then opens the 3D viewer and live telemetry. A new environment uses Python 3.13. If needed, the shortcut verifies a pinned [uv](https://docs.astral.sh/uv/guides/install-python/) download and uses it to get Python under `.local/`. Existing environments need 64-bit CPython 3.10–3.13.

**Later runs** use the same file. Setup skips installation when the environment and dependency declarations are unchanged. You can work offline. Keep `.venv` and `.local` on the computer that created them. For the lightweight Pi setup use [the base install](#run-your-first-experiment).

**Mac first run** — If Finder cannot execute the file, open Terminal in the project folder and run `bash "Start V1.command"`. If Apple command line tools are missing, run `xcode-select --install`, finish the installer and open the shortcut again. The project selects [MuJoCo's macOS launcher](https://mujoco.readthedocs.io/en/3.3.7/python.html#passive-viewer) for you.

**Install without opening windows** — Use `& ".\Start V1.cmd" --install-only` in PowerShell or `bash "Start V1.command" --install-only` on a Mac. This also refreshes dependencies and repeats the model check. If a copied or incompatible `.venv` blocks startup, close Python, rename that folder and launch again.

**Already set up?** Open [control.py](Workspace/Systems/control.py), change `KNEE_GOAL_DEG` from `30.0` to `20.0`, and press **F5** in [the VS Code workspace](embedding_control.code-workspace).

**Testing at home?** Open [V1 in 3D](#view-v1-in-3d) or try the [two-joint MuJoCo bench](#run-the-controller-against-mujoco). See the [update log](CHANGELOG.md) and [two-day lab](Libraries/microban_sim/LAB.md).

## View V1 in 3D

The [desktop shortcut](#start-with-one-double-click) opens the full V1 lower body with the two-servo controller. Use a graphical desktop with OpenGL and a browser. For manual installation on Windows, follow the PowerShell steps below. On a Mac with the environment installed, use `.venv/bin/mjpython main.py --viewer`.

**First checkout** in PowerShell

```powershell
git clone https://github.com/NguyenNhatAnhBusinessGit/hust-microban-embedding_control.git
cd hust-microban-embedding_control
py -3.13 -m venv .venv
```

**Already have the project?** From your existing checkout on `main`, run `git pull --ff-only origin main` instead. Create `.venv` with the command above if you do not have one yet.

**Install and launch** from the project root

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[mujoco]"
.\.venv\Scripts\python.exe main.py --viewer
```

The native window and live browser plots show the same 30-second session. The teal right shin bends toward 30° and the purple left foot rolls toward 10°, then both hold. Close the MuJoCo window to finish early. The terminal prints a link to `runs/<run>/report.html`. If your browser does not open, use the printed `Live telemetry` URL.

**For the next run**, change `KNEE_GOAL_DEG` or `ANKLE_GOAL_DEG` in [control.py](Workspace/Systems/control.py). Select **Full V1 in 3D + live telemetry** in [VS Code](embedding_control.code-workspace) and press **F5**, or use this shortcut to return to your prompt while the session runs.

```powershell
.\.venv\Scripts\python.exe Workspace\Systems\control.py
```

**Scope** — The pelvis is fixed 0.35 m above the floor. Your controller moves two joints while the other ten aim for zero. This exercises control and telemetry on the full V1 geometry. Walking and balance need a [free pelvis](#replay-a-saved-run) and a gait controller.

Add `--seconds 60` or `--delay-ms 20` to `main.py --viewer` to change the duration or command delay. If a machine lacks a working 3D display, use the [two-joint bench](#run-the-controller-against-mujoco). See [viewer behavior and model credits](Libraries/microban_sim/README.md#passive-3d-viewer) for custom models and the nonblocking Python API.

## Drive all 12 joints with latency and backlash

Add `--biped` to command both legs. This example gives every joint 15 ms of command delay and 0.8° of backlash. You can also select **12 joints + calibration demo** in VS Code.

```powershell
.\.venv\Scripts\python.exe main.py --biped --viewer --delay-ms 15 --backlash-deg 0.8 --seconds 10
```

Edit the motion in [biped.py](Workspace/Systems/biped.py) and the per-joint values in the [default configuration](Workspace/Dictionaires/default_bipedal_configurations.json). See the [calibration guide](Libraries/equations/CALIBRATION.md) for the equations, units and limits. If Python cannot find `assemblies` after a pull, repeat the install command above once.

## Run an exported policy

`--policy` gives all 12 joints to a policy exported by Isaac Lab 3.x. The folder `policies/dummy_v1` holds a stand-in with a realistic network that only keeps a slightly bent stance. It cannot balance. Install the extra once.

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[mujoco,policy]"
.\.venv\Scripts\python.exe main.py --policy policies/dummy_v1 --viewer
```

Add `--free-pelvis` to let V1 stand on the floor. To use another policy, change the folder. See the [policy guide](Libraries/README.md#run-a-policy) for the files it needs and what is refused.

## Measure control timing

This runs the 12 joints in real time on virtual servos and reports how long each part of a tick takes. It works without MuJoCo, so it also runs on the Pi. It never opens a port.

```powershell
.\.venv\Scripts\python.exe -m tools.benchmark --policy policies/dummy_v1 --seconds 30
```

On the Pi, use `.venv/bin/python`. At 100 Hz each tick has 10 ms. **Missed** counts the ticks still working when the next was due. The numbers are saved as `benchmark.json` beside the report, which plots every tick.

| Part | What it covers |
| --- | --- |
| read | Ask every servo for its state and check for faults |
| control | Safety callbacks and the controller, including the policy |
| write | Send the targets |
| observe | Graphs and displays |
| log | Hand events to the recording |
| simulate | Move the virtual servos. A real robot does not have this |

**Watching live costs time.** With `--live` on a Pi 5, no tick missed its deadline, but the slowest took 9 of its 10 ms. Without a viewer it was 3 ms.

**The time messages need on a real servo cable is not included.** Measure that with the adapter and at least one servo connected. This only reads and cannot move a servo.

```text
.venv/bin/python -m tools.time_servos --port /dev/ttyACM0
```

## Try a policy on the Pi

One command on your PC checks the policy, sends it, runs the timing test on the Pi and copies the report back to `runs/pi-...`.

```powershell
.\.venv\Scripts\python.exe -m tools.run_on_pi --policy policies/dummy_v1
```

The live page opens in your browser through SSH, so the Pi opens nothing to the network. The Pi must be on, reachable as `ssh microban` with a key, and on the same commit. Add `--update` to pull the latest code there first. **It uses virtual servos and never moves the robot.**


## Replay a saved run

Replay sends a run's saved commands to MuJoCo again and measures how far the simulated joints and body rotation are from the log. First record V1 standing on the floor. `--free-pelvis` drives all 12 joints and records a simulated IMU.

```powershell
.\.venv\Scripts\python.exe main.py --free-pelvis --delay-ms 15 --seconds 5
```

Then replay it with a different delay. Replace `RUN_ID` with the folder name from the **Report** link.

```powershell
.\.venv\Scripts\python.exe -m tools.replay runs\RUN_ID --delay-ms 0
```

The terminal lists the mean and largest error of each joint. The new report overlays the measured and simulated motion. Leave out `--delay-ms 0` and the error is zero, because the replay then uses the values the run was recorded with. See the [replay guide](Libraries/microban_sim/README.md#replay-a-saved-run) for real robot logs, the Python API and the limits.

## Run your first experiment

Use Python 3.10 or newer. These commands use Python 3.13 in PowerShell from the repository root.

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e .
.\.venv\Scripts\python.exe main.py
```

The default run covers five simulated seconds. The knee aims for 30° and the ankle for 10°. The terminal prints both positions twice per simulated second. Open the final **Report** link and drag the time slider to compare the two joints. Each run keeps its own folder under `runs/`.

In VS Code, **F5** debugs the whole workspace and **Ctrl+Shift+B** runs it. Both launch [main.py](main.py). The files in `Workspace/Systems` register work when the application starts.

## Run the controller against MuJoCo

Use the optional desktop physics package to test the same STS3215 commands and signals on two independent supported joints. The default launch still uses the lightweight simulator. On a Pi, install the base project with `python -m pip install -e .` and omit the MuJoCo option. Both modes are offline.

1. From the project root, use the virtual environment above. Install the optional dependency once.

   ```powershell
   .\.venv\Scripts\python.exe -m pip install -e ".[mujoco]"
   ```

2. Select **embedding_control • MuJoCo + live telemetry** in VS Code and press **F5**, or run

   ```powershell
   .\.venv\Scripts\python.exe main.py --mujoco --live --seconds 10
   ```

3. Click near the start of the graph. Compare the command, the delayed target and the measured response. The starter goals are knee 30° and ankle 10°. Open `runs/<run>/mujoco.json` for the first time each joint hit the torque cap and its total time at the cap.
4. Change a goal in [control.py](Workspace/Systems/control.py) or repeat with an artificial 20 ms delay.

   ```powershell
   .\.venv\Scripts\python.exe main.py --mujoco --delay-ms 20 --seconds 1
   .\.venv\Scripts\python.exe -m Workspace.Examples.mujoco_loop
   ```

The first command prints an offline report. The second runs a separate [low-level loop](Workspace/Examples/mujoco_loop.py) and prints a knee response to 15° then 5°. Leave the control and telemetry scripts independent of the physics engine. See [setup_mujoco, get_model and signal binding](Libraries/microban_sim/README.md) for custom models, timing and limits.

## Watch telemetry live

Telemetry is the timestamped feedback, commands and events produced during a run. Open **Run and Debug → embedding_control • Live telemetry** and press **F5**. The equivalent terminal command is

```powershell
.\.venv\Scripts\python.exe main.py --live --seconds 15
```

The browser opens a read-only page on this computer. Click a plot or drag the slider to inspect every graph at the same instant. **Pause view** freezes only the display. **Follow live** catches up. The live window shows the latest 500 readings per motor and up to 50 recent incidents. When the run ends, the tab receives the full session and the server closes. Reopen `runs/<run>/report.html` from the terminal's **Report** link. Use `--no-browser` with `--live` to open the printed URL yourself within ten seconds.

### Add a servo and plot its signals

1. **Register it.** In [robot.py](Workspace/Init/robot.py), replace the empty `EXTRA_SERVOS` tuple. Give each simulated motor a unique ID and name. The default practice profile works for this exercise.

   ```python
   EXTRA_SERVOS: tuple[ServoConfig, ...] = (ServoConfig(3, name="hip"),)
   ```

   Run once. The hip gets its own card and appears on the joint speed plot. Its position stays at zero until you command it.

2. **Set a goal.** In [control.py](Workspace/Systems/control.py), put these lines inside `setup`, before `def update`.

   ```python
   hip = ctx.motor("hip")
   hip_loop = JointStepController()
   ```

   Add this line inside the existing 50 Hz `update(dt_s)` alongside the two other commands.

   ```python
   hip.step_control(hip_loop, goal_deg=12.0, dt_s=dt_s)
   ```

3. **Name a graph and select the value.** In [telemetry.py](Workspace/Systems/telemetry.py), add these lines once inside `setup`, outside the motor loop.

   ```python
   hip = ctx.motor("hip")
   graph = runtime.graphs.create_graph("Hip feedback", unit="°")
   graph.plot(hip.sampled, lambda sample: sample.position_deg, series=hip.name)
   ```

   Run again. **Hip feedback** appears under **Signal graphs**. The graph uses the sample's timestamp and needs no extra bus reads. To calculate a value yourself, replace the `graph.plot(...)` line with this listener.

   ```python
   def on_sample(sample: ServoState) -> None:
       graph.add_value(sample.time_s, abs(sample.position_deg), series="Magnitude")


   hip.sampled.connect(on_sample)
   ```

Use `ctx.knee` or `ctx.ankle` in place of `ctx.motor("hip")` to plot either starter joint directly. The [graph reference](Libraries/README.md#timestamped-graphs) covers multi-series plots and export.

## Write your first controller

[control.py](Workspace/Systems/control.py) creates a separate `JointStepController` for each joint. Its `step()` method receives the goal, measured angle and elapsed seconds. The starter returns the goal directly.

Try limiting the command to 30 degrees of travel per second. Replace the starter's `step()` method with this one, keeping it inside the class.

```python
def step(self, goal_deg: float, measured_deg: float, dt_s: float) -> float:
    error = goal_deg - measured_deg
    max_change = 30.0 * dt_s
    change = max(-max_change, min(error, max_change))
    return measured_deg + change
```

Run again. At 50 Hz, the first update can request a change of 0.6°. The report should now show the **command** approaching the **goal** in small steps. The **measured angle** comes from the simulated encoder. The method returns the next absolute angle in degrees.

## Listen for an event

Create `Workspace/Systems/watch_knee.py` with the code below. The runtime discovers it on the next launch.

```python
"""Observe knee samples for this run. The motor releases the listener on close."""

from microban_control import ServoState

from CoreService import RobotContext, RobotRuntime


def setup(ctx: RobotContext, runtime: RobotRuntime) -> None:
    def crossed(sample: ServoState) -> None:
        print(f"Knee crossed 15 degrees at {sample.time_s:.2f} s")

    ctx.knee.sampled.when(lambda sample: sample.position_deg >= 15, crossed)
```

The message appears once when the knee reaches 15°. A reading below 15° rearms it. This observer uses the same reading as the controller, so it adds no bus traffic. To disable the script, rename it to `_watch_knee.py`.

For another system, copy [\_template.py](Workspace/Systems/_template.py) beside itself under a new name or use the **mbsystem** snippet. Only one system may command a given joint in a tick.

## How one tick works

The runtime reads the devices, checks their health, runs the controllers and sends validated commands. Observers can then display the cached readings. The next tick shows how the joints responded.

| I want to… | Start here |
| --- | --- |
| Change the 100 Hz clock or run length | [main.py](main.py) |
| Change IDs, joint direction or profiles | [Workspace/Init/robot.py](Workspace/Init/robot.py) |
| Change the 50 Hz control law or goals | [Workspace/Systems/control.py](Workspace/Systems/control.py) |
| Command hips, knees and ankles on the full V1 | [Workspace/Systems/biped.py](Workspace/Systems/biped.py) |
| Send a policy to the Pi and time it | [Try a policy on the Pi](#try-a-policy-on-the-pi) |
| Check that a computer keeps up | [Timing](#measure-control-timing) |
| Train a policy that fits this robot | [Isaac Lab requirements](Libraries/microban_policy/ISAAC_LAB.md) |
| Run a policy exported from Isaac Lab | [Policy guide](Libraries/README.md#run-a-policy) |
| Change latency, friction, damping or backlash | [Calibration guide](Libraries/equations/CALIBRATION.md) |
| Compare a saved run with MuJoCo | [Replay a saved run](#replay-a-saved-run) |
| Display measurements or listen for faults | [Workspace/Systems/telemetry.py](Workspace/Systems/telemetry.py) |
| Run a standalone loop or simulate an overload | [Examples and logging](Libraries/README.md) |
| Understand scheduling and device ownership | [Architecture](agents/DESIGN.md) |
| Work with Claude or Codex | [Shared agent workflow](agents/README.md) |

## Check your change

Run `.\.venv\Scripts\python.exe -m unittest discover` or choose **embedding_control • Run tests** in VS Code. The simulator and tests run without the separate Velxio project.

For a run, inspect `report.html` for plots, `graphs.json` for custom series, `samples.csv` for readings and `events.jsonl` for individual decisions. The JSON files `profiles.json`, `runtime.json` and `summary.json` record settings, scheduling and results.

All readings here are simulated. The external encoder mirrors the knee. The IMU is stationary except on the full V1 in MuJoCo, and the load field does not measure shaft torque.
