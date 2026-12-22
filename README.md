# embedding_control

**Start in [Workspace/Systems/control.py](Workspace/Systems/control.py).** Edit `JointStepController.step()` and press **F5**. The starting implementation passes the goal through unchanged. Return an absolute joint angle in degrees. Each motor has its own controller instance.

## New checkout

From the root of a new checkout on Windows, create a local environment once. The team workspace targets Python 3.10 or newer. These commands use Python 3.13.

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e .
.\.venv\Scripts\python.exe -m unittest discover
```

The simulation and unit tests run without hardware or additional project files. The optional Velxio check requires the separate `Velxio-STS3215` folder and the development dependencies in the [library guide](Libraries/README.md). Local runs, virtual environments and backups stay outside Git.

## First run

1. Open [embedding_control.code-workspace](embedding_control.code-workspace) in VS Code, or open this entire folder. The workspace uses the local `.venv` interpreter.
2. Press **F5** to debug the whole workspace or **Ctrl+Shift+B** to run it. From PowerShell use `.\.venv\Scripts\python.exe main.py`. Running a system file individually only defines its functions.
3. Open the printed report link. Compare the knee and ankle at the same simulated time. For a first edit, change `KNEE_GOAL_DEG` to 20, run again and compare the two folders under `runs/`.

| Where | What to change |
| --- | --- |
| [Workspace/Systems/control.py](Workspace/Systems/control.py) | Your controller, goals and control rate |
| [Workspace/Systems/telemetry.py](Workspace/Systems/telemetry.py) | Terminal readouts and signal listeners |
| [Workspace/Init/robot.py](Workspace/Init/robot.py) | Motor IDs, profiles, mounting direction and sensors |
| [main.py](main.py) | Master clock, duration and output directory |
| [CoreService](CoreService) | Runtime, shared robot context and scheduling |
| [Libraries](Libraries/README.md) | Actuators, sensors, signals, logging and utilities |

## Add a script

Copy [\_template.py](Workspace/Systems/_template.py) beside itself as `balance.py`. Or type **mbsystem** in a new Python file in that folder and accept the VS Code snippet. Press **F5**. No edit to `main.py` is needed. Prefix the filename with `_` to disable it.

Each public Python module directly inside `Workspace/Systems` is imported by name in alphabetical order. Keep imports free of side effects. Define `setup(ctx, runtime)` and keep state in that function or on an object it creates. Setup runs once per launch with the same typed `RobotContext` for all systems. Startup creates fresh devices, registers the systems, reads the first healthy frame and publishes `runtime.on_ready`.

## Schedule work

| Callback | When it runs |
| --- | --- |
| `runtime.connect_safety(check)` | After fresh readings and the built-in health checks |
| `runtime.connect_control(update, hz=50)` | Computes targets after the safety checks |
| `runtime.connect_stepped(display, hz=10)` | Observes cached feedback after command dispatch |
| `runtime.stepped.connect(fn)` | Receives every completed tick |
| `runtime.on_shutdown.once(fn)` | After the runtime attempts to stop both motors |

Scheduled functions receive `dt_s` in seconds. Omitting `hz` uses every tick. Choose integer rates up to the master frequency. The first callback uses a nominal interval, then each receives its actual elapsed simulation time. A 30 Hz task on a 100 Hz clock alternates between three and four ticks. Lower priority numbers run first within each phase. Ties use registration order. Handles support `disconnect()` and `reconnect()`.

Read `ctx.knee.latest` and `ctx.ankle.latest`. The runtime polls each motor once per tick, including one final read after the last advance. In a control callback, `step_control()` uses that frame. Motion requests wait for every controller to finish. Give each joint one writer per tick. A failed check, invalid target or controller exception interrupts the run before dispatch. Bus writes are sequential. A bus failure during dispatch can leave one command acknowledged. The runtime attempts to stop each motor independently. Use `runtime.request_stop("reason")` for an intentional early stop.

Keep essential checks in the safety or control callbacks. Observer and signal exceptions are logged and isolated. Simulated time advances as fast as Python can process it. The encoder mirrors the knee and the IMU represents a stationary body. No physical device is connected.

## Files and tests

Each run saves an interactive `report.html`, `samples.csv`, `events.jsonl`, `profiles.json`, `summary.json` and `runtime.json` with the loaded scripts, schedule and any stop request. See the [library guide](Libraries/README.md) for the data fields, independent examples, tests and installation on another machine.

The original scripts live in [Workspace/Examples](Workspace/Examples). The old `practice.py`, `practice.cmd` and `my_loop.py` entry points still work. Explorer hides caches, packaging files, these entry points and development tools via [settings](.vscode/settings.json). The **embedding_control • Run tests** task runs the full suite. In a terminal use `.\.venv\Scripts\python.exe -m unittest discover`.
