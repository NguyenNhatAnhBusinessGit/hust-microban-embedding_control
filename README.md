# embedding_control

Run a simulated knee and ankle from Python. Change a target, watch the joint move, then open a report that compares the goal, the command and the measured angle. You can do the whole exercise offline without a motor or a simulator account.

**Already set up?** Open [control.py](Workspace/Systems/control.py), change `KNEE_GOAL_DEG` from `30.0` to `20.0`, and press **F5** in [the VS Code workspace](embedding_control.code-workspace).

## Run your first experiment

Use Python 3.10 or newer. These commands use Python 3.13 in PowerShell from the repository root.

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e .
.\.venv\Scripts\python.exe main.py
```

The default run covers five simulated seconds. The knee aims for 30° and the ankle for 10°. The terminal prints both positions twice per simulated second. Open the final **Report** link and drag the time slider to compare the two joints. Each run keeps its own folder under `runs/`.

In VS Code, **F5** debugs the whole workspace and **Ctrl+Shift+B** runs it. Both launch [main.py](main.py). The files in `Workspace/Systems` register work when the application starts.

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
| Display measurements or listen for faults | [Workspace/Systems/telemetry.py](Workspace/Systems/telemetry.py) |
| Run a standalone loop or simulate an overload | [Examples and logging](Libraries/README.md) |
| Understand scheduling and device ownership | [Architecture](agents/DESIGN.md) |
| Work with Claude or Codex | [Shared agent workflow](agents/README.md) |

## Check your change

Run `.\.venv\Scripts\python.exe -m unittest discover` or choose **embedding_control • Run tests** in VS Code. The simulator and tests run without the separate Velxio project.

For a run, inspect `report.html` for graphs, `samples.csv` for readings and `events.jsonl` for individual decisions. The JSON files `profiles.json`, `runtime.json` and `summary.json` record settings, scheduling and results.

All readings here are simulated. The external encoder mirrors the knee, the IMU is stationary and the load field does not measure shaft torque.
