# Library reference and standalone demos

A small Python library for experimenting with two virtual STS3215 servos, a single-turn encoder and a six-axis IMU. The package runs offline. No imports open a port. The [design guide](../agents/DESIGN.md) explains which object owns each decision.

## Start in VS Code

For the optional desktop backend, see [MuJoCo simulation and servo bindings](microban_sim/README.md). The base package can run without native simulation dependencies.

For the 12-joint body, its parts and simulated drive losses, see the [calibration guide](equations/CALIBRATION.md).

For the normal workspace, follow the [first run](../README.md). The two examples below own their simulation clocks and run separately. Double-click [practice.cmd](../Workspace/Examples/practice.cmd) or run this from the project root.

```powershell
.\.venv\Scripts\python.exe -m Workspace.Examples.practice
```

Open the newest folder under `runs/`. Inspect `profiles.json`, `position.svg`, the complete `events.jsonl` stream and the Microban-compatible `trial.json`. The demo rejects a negative right-knee angle, moves two virtual joints, injects an overload on ID 2 and records its recovery. It advances a deterministic clock. Simulated steps do not predict hardware performance.

**First edit** — In [practice.py](../Workspace/Examples/practice.py), change the target from 30 to 20 degrees and the listener threshold from 15 to 10. Run again. Compare the crossing and arrival times. Change one value at a time when studying cause and effect.

## Standalone control example

Edit `MyController.step()` in [my_loop.py](../Workspace/Examples/my_loop.py) and run `.\.venv\Scripts\python.exe -m Workspace.Examples.my_loop`. Its starting implementation passes the requested angle straight through. Open the printed `report.html` in a browser. Switch plots or drag the shared time slider. The fault demo in [practice.py](../Workspace/Examples/practice.py) also allows jumping to overload and recovery times.

In your own file, import `record_run` from `microban_control` and wrap your existing loop in `with record_run(knee, ankle, step_s=dt, label="Trial A") as folder:`. Add `parameters={"kp": kp}` for custom gains. Each run gets a new UTC folder inside `runs/`. Give all devices distinct names and use the same simulation clock. The logger subscribes to events and makes no motor calls.

| File | What it records |
| --- | --- |
| `profiles.json` | Source, model, calibration, limits, monitoring, nominal step and your parameters |
| `events.jsonl` | One event per line, flushed during the run. Includes reads, accepted writes, limits, faults, recovery and any attached encoder or IMU samples |
| `samples.csv` | One row per fresh servo reading, including time, actual sample interval, active goal, command, angle, error, ticks, speed, voltage, current, temperature, load, status and active faults |
| `summary.json` | Sample counts, per-motor tracking errors, peaks, timing, event counts and completion status |
| `graphs.json` | Full history of custom plots with name, unit and named series of `[time_s, value]` points |
| `report.html` | Offline plots and incident times. Keep the sibling files for the download links |

A control tick reads feedback before writing its next command. A CSV reading uses the goal and acknowledged command already active at that time. An initial reading without a command has blank goal and error. Signed error is **goal minus measured angle** in degrees. Statistics include all commanded samples, even during a fault. For a controller's exact input and output in one record, inspect `commanded` events for `sample_time_s`, `measured_deg`, `goal_deg`, `target_deg` (output), `dt_s` and `controller`.

Use this for short offline runs. Samples are held in memory until the context exits, including during usual Python exceptions. A forced process kill can leave just the setup and partial event journal. Completion means the recording context exited normally. Check the incident list separately. The logger never stops a servo. Keep shutdown in your own `finally` block.

### Label where the data came from

Every run records a `source` in `profiles.json`, `summary.json` and the report header.

| Source | Use it for | How it is set |
| --- | --- | --- |
| `simulation` | Virtual servos, including MuJoCo | Automatic |
| `bench` | Real hardware | Pass `source="bench"` |
| `synthetic` | Made-up data, such as a test with a known answer | Pass `source="synthetic"` |

A serial stream cannot show whether a real servo is on the other end. `record_run` therefore refuses to start on one until you pass a source. It also refuses to label virtual servos as `bench`. `JointTrace` always needs a source. The names match the team's trial format.

### Load a saved run

```python
from microban_control import load_run

run = load_run("runs/20261224T071421032131Z")
print(run.source, run.status, run.label)
for command in run.commands["R_J4_Knee_Pitch"]:
    print(command.time_s, command.target_deg)
for sample in run.samples["R_J4_Knee_Pitch"]:
    print(sample.time_s, sample.position_deg)
```

Use your own folder name. `samples` and `commands` are keyed by servo name, `encoders` and `imus` by sensor name. `events` keeps everything in the logged order, including faults and stops. The records are the same types that were logged. Check `run.source` before you mix or compare runs.

`status` is `complete`, `interrupted` after an exception, or `partial` if the process was killed or is still recording. A partial run loads up to its last whole event. A damaged run raises `ValueError` with the file and line. Loading never changes the folder.

To run the saved commands through MuJoCo and compare the motion, see the [replay guide](../Libraries/microban_sim/README.md#replay-a-saved-run).

## Timestamped graphs

Each runtime owns a [Graphs](microban_control/graph.py) registry. Create a graph once during system setup. It holds one unit and any number of named series. A device signal supplies the timestamp automatically through `plot`. This example overlays every servo at its native sample rate.

```python
angles = runtime.graphs.create_graph("Joint angles", unit="°")
for motor in ctx.motors:
    angles.plot(motor.sampled, lambda sample: sample.position_deg, series=motor.name)
```

For arbitrary calculations, call `angles.add_value(time_s, value, series="Estimate")` from a listener. Use the device clock in seconds. Each series accepts finite values and nondecreasing times. The cursor uses the last value at or before the selected time, including the last of any equal timestamps. Skip unavailable readings. A blank command error before the first accepted target is expected.

The runtime disconnects graph bindings on exit. To stop early, disconnect the connection returned by `plot`. For a standalone loop, import `Graphs` from `microban_control`, create `graphs = Graphs()`, pass `graphs=graphs` to `record_run` and call `graphs.close()` in your own `finally`. Use `graphs.snapshot()` for independent copies or `graphs.snapshot(tail=100)` for the last 100 points per series.

The [live viewer](../README.md#watch-telemetry-live) refreshes about five times per second. It reads a rolling copy, while the recorder keeps all samples. Live mode paces the simulated clock against wall time. The normal launch runs as fast as possible. Both keep the same simulated timestamps. This is a short-run, in-memory tool. The viewer cannot issue commands.

## A single servo

```python
from microban_control import FaultCode, STS3215, ServoBus, ServoConfig, SimTransport, V1_RIGHT_KNEE

sim = SimTransport()
bus = ServoBus(sim)
knee = STS3215(bus, ServoConfig(1, profile=V1_RIGHT_KNEE), clock=sim.now)
print(knee.limits.min_deg, knee.limits.max_deg)
print(knee.profile.model)
knee.target_reached.once(print)
knee.faulted.connect(print, where=lambda f: f.code == FaultCode.OVERLOAD)
knee.recovered.connect(print)
knee.sampled.when(lambda sample: sample.position_deg >= 15, print)
knee.move_to_position(30)
for _ in range(50):
    sim.advance(0.02)
    knee.poll()
knee.stop()
knee.close()
```

All public joint angles are in **degrees**. The device driver converts to encoder ticks using `zero_ticks + direction * degrees * 4096 / 360`. It rounds inside the allowed interval. A move outside the profile raises `CommandRejected` before transport I/O. The first valid move polls if there is no cached sample. Later commands require fresh, fault-free telemetry. Use `latest` for cached data, `poll()` for a new reading and `get_current_position()` for a fresh angle. A successful goal write means the chip replied. Arrival is a separate observation.

Give both devices the **same bus** and different IDs. Close a servo before reusing its ID. The starter's `objects.actuator` and `utilities.controls` files forward to the new library from this workspace. Use the canonical imports above in installed code. The old one-argument serial-port placeholder is replaced by explicit bus and configuration arguments.

## Run a policy

`Policy` runs a network exported from Isaac Lab 3.x with [LEAPP](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/policy_deployment/05_leapp/exporting_policies_with_leapp.html). Install the extra with `python -m pip install -e ".[policy]"`. It does not need PyTorch. **Before training, read [what the export must look like](microban_policy/ISAAC_LAB.md).**

```python
from microban_policy import Policy

policy = Policy.load("policies/dummy_v1")
print(policy.spec.rate_hz, policy.spec.joints)
runtime.mount_policy(policy)  # before runtime.start()
```

| File in the folder | Purpose |
| --- | --- |
| one `.yaml` | Written by the export. Lists the inputs, outputs, joint order, rate and checksum |
| `.onnx` | The network, with its input and output processing |
| `.safetensors` | Starting values, such as the last action. Only present if the policy has a memory |
| `start_pose.json` | **You add this one.** The training default angle of each joint in rad. Without it the run starts with every joint at zero and warns |

The robot can supply joint angles and speeds, pelvis orientation, pelvis rotation rate and a walking command. The only accepted action is a joint position target. The controller sends a zero command unless you set `command`.

**Smallest example** — [one_servo.py](../tools/one_servo.py) reads one simulated servo, asks the policy and moves the servo. Run it with `python -m tools.one_servo`.

**Refused before anything moves** — a missing or extra joint, any other input or output, a rate that does not divide the 100 Hz clock, a failed checksum, or a start pose past a limit.

**During a run** — the joints move to the start pose at 30°/s or less, wait 0.5 s, then the policy starts from its initial memory. A target past a limit is held at the limit. The first time for each joint prints a warning, the report plots every case, and `runtime.json` keeps the count and the worst angle. A number that is not finite stops the run.

The servos cannot take the stiffness and damping used in training. If the export includes them and they differ from the [calibration profile](equations/CALIBRATION.md) by more than 10%, the run prints a warning.

MuJoCo supplies the exact pelvis orientation. Without MuJoCo it is a fixed upright value, which is enough for timing and useless for balance. The real robot still needs an IMU driver and a tilt estimate. Make another dummy with `python -m tools.make_dummy_policy policies/NAME`.

## Connect a real servo

The same `ServoConfig` works for a simulated and a real servo. The address decides. Without `Hardware` the servo is simulated.

```python
from microban_control import Hardware, ServoConfig, ServoLink, connect

SERVO = ServoConfig(1, name="bench")

with connect([SERVO]) as rig:                                         # simulated
    print(rig["bench"].poll())

with connect([SERVO], Hardware(ServoLink("/dev/ttyACM0"))) as rig:    # real, read-only
    print(rig["bench"].poll())
```

All servos share one USB cable, so an address is the port plus the servo ID. The ID is written only in `ServoConfig`. Install the serial package once with `python -m pip install -e ".[serial]"`. On Linux the user must be in the `dialout` group.

**Start with the read tool.** It has no option to move a servo. Connect one servo at a time, because new servos usually share ID 1.

```text
.venv/bin/python tools/read_servo.py --port /dev/ttyACM0 --scan
.venv/bin/python tools/read_servo.py --port /dev/ttyACM0 --id 1 --seconds 10
```

[ServoPort](microban_control/port.py) checks every message before it reaches the cable.

| Message | Read-only (default) | With a `MotionPermit` |
| --- | --- | --- |
| Ping, read, torque off | Allowed | Allowed |
| Move to a position | Refused | Only for a named ID, within 5° of a reading at most 0.2 s old |
| Settings, ID changes, messages to all servos, anything else | Refused | Refused |

A refusal raises `GateError` and is not recorded as a servo fault. Joint limits are checked first. To allow movement, name the servos with `ServoLink(device, motion=MotionPermit(frozenset({1})))`. When that `connect()` block ends, each named servo gets one torque-off attempt, so support a loaded joint before it ends. A lost cable closes the port until you connect again. Moves are never resent.

**Limits** — This was tested with virtual servos on a fake cable. No real servo has been tried yet. The gate is not an emergency stop. If the computer freezes, a servo can keep holding its last position, so keep its power switch within reach. No speed is set, so each step can run at the servo's own speed. The voltage and current warnings are still the simulator's values. Pass `source="bench"` when recording a real servo. `main.py` stays simulation-only.

## Choose a profile

| Preset | Joint range | Purpose |
| --- | --- | --- |
| `PRACTICE` | −45° to 45° | generic simulated joint |
| `V1_RIGHT_KNEE` | 0° to about 77° | R_J4_Knee_Pitch, V1 logical ID 24 |
| `V1_LEFT_ANKLE` | about −25° to 25° | L_J6_Ankle_Roll, V1 logical ID 16 |

IDs 1 and 2 belong to the virtual bench. Logical joint IDs describe the team model. The V1 presets preserve the exact radian limits in the corrected 100-step URDF. Verify the real joint's sign, center and clearance separately.

```python
from dataclasses import replace
from microban_control import PRACTICE, ActuatorLimitProfile, PIDProfile, PIDLoop

small = replace(
    PRACTICE,
    name="bench",
    limit_profile=ActuatorLimitProfile("bench", -12, 12),
    monitor=replace(PRACTICE.monitor, max_load_fraction=0.6),
    pid_profile=PIDProfile("offline", kp=2, ki=0, kd=0),
)
loop = PIDLoop.from_profile(small, max_rate_deg_s=15)
```

Pass `small` into a new `ServoConfig`. Create one loop per controlled joint. Call `servo.step_control(loop, goal_deg=8, dt_s=0.02)` on your schedule. A custom [ControlLoop](microban_control/controller.py) implements `step` and `reset`. The PID example converts error to a bounded rate and integrates one step from the measured angle. Its gains are for the Python outer loop. It never writes the servo's onboard PID. Reset after interruptions. This is a teaching example without a real-time deadline guarantee.

## Signals and failures

`from microban_signals import Signal` works without the robot classes. The API follows [LemonSignal](https://data-oriented-house.github.io/LemonSignal/classes/signal.html) and its [connection lifecycle](https://data-oriented-house.github.io/LemonSignal/classes/connection.html). Python signals have a single typed payload. Use an immutable dataclass for several fields.

```python
from microban_signals import Signal

angle = Signal[float]()
listener = angle.connect(print)
angle.fire(12.0)
listener.disconnect()
listener.reconnect()
angle.once(print)
angle.when(lambda value: value > 20, print)
angle.fire(23.0)
angle.destroy()
```

- `connect`, `once` and `when` return a connection with `connected`, `disconnect()` and `reconnect()`. One-shot listeners detach before calling back. Use `connect(fn, where=predicate)` for every match. Use `when(predicate, fn)` for a threshold that fires on the first true sample and rearms on false.
- `await signal.wait(timeout=1)` waits for the next payload while a separate task drives the source. `Signal.wrap(source)` forwards messages. `disconnect_all()` removes subscriptions and releases waiters. `destroy()` also detaches forwarding and prevents reuse.
- Callbacks run synchronously on one thread, newest first. New connections begin on the next fire. A failed listener is logged, then delivery continues. Keep handlers short and queue work for the next iteration. Do not recursively poll or command a device from its listeners.
- `sampled`, `faulted`, `recovered` and `events` are common to sensors and actuators. `commanded`, `limit_hit`, `rejected`, `target_reached` and `stopped` belong to actuators. `faults` reports current issues. Fault and recovery notifications are edge-triggered. Check `FaultCode` for stale data, malformed replies, overload, thresholds and missed targets.
- Call `rig.check_health()` every tick, including when samples stop. No thread runs in the background. Catch `BusError` after a communication failure. The last good sample remains cached. Obtain healthy telemetry before requesting another target. A timeout after a write leaves the actual device state uncertain.
- A fault blocks new moves. It cannot cancel a target already sent. `stop()` explicitly requests simulated torque-off. `close()` only releases software resources. A stopped event records a reply to the request. It does not guarantee a mechanical brake or a safe pose.

## Compose a body

```python
from microban_control import DeviceGroup, Encoder, IMU, ServoBus, ServoConfig, SimTransport, STS3215

sim = SimTransport()
knee = STS3215(ServoBus(sim), ServoConfig(1), clock=sim.now)
encoder = Encoder("knee-encoder", clock=sim.now)
imu = IMU("pelvis", clock=sim.now)
body = DeviceGroup("leg", knee, encoder, imu)
body.events.connect(print)
knee.poll()
encoder.update(2060)
imu.update((0, 0, 9.80665), (0, 0, 0))
body.check_health()
body.close()
for device in (knee, encoder, imu):
    device.close()
```

The IMU accepts already aligned acceleration in m/s² and angular velocity in rad/s, subtracts configured biases and flags saturated inputs. It does not estimate orientation. The encoder reports one signed turn relative to zero. Both accept injected samples. A group forwards events and health checks without owning its members. Use unique names across the tree.

## Test and package

The runtime uses the standard library. For the development checks, install the optional tools into the project environment.

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m unittest discover -v
.\.venv\Scripts\python.exe -m mypy
.\.venv\Scripts\python.exe -m ruff check
```

### Optional Velxio check

[The driver](microban_control/servo.py) implements the training chip's ping, read, position and torque-off commands. If the team has supplied `Velxio-STS3215/Pi5-Practice.vlx` in a sibling directory next to the checkout, run `.\.venv\Scripts\python.exe -m tools.check_velxio`. [The check](../tools/check_velxio.py) runs the two compiled modules with simulated power, clock and UART. It does not start a hosted trial or verify physical wiring. The separate project contains `chip.c` and its own bench guide.

For a real cable, see [Connect a real servo](#connect-a-real-servo). For an existing simulated serial stream, use `ServoBus(SerialTransport(stream))` with finite read and write timeouts. Use one owner per stream. Current and load are simulated registers. A high load is not a measured shaft torque. The local fake, WASM host and actual hardware are different environments.
