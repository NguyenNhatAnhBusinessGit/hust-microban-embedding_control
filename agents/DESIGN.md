# Object ownership and signals

This is the design contract for the offline Python workspace. See the [agent workflow](README.md) for checks and the [library guide](../Libraries/README.md) for standalone use.

**Give each piece of state one owner.** Send requests through that object's public methods. Read current values through its public properties and subscribe to its typed signals for changes. The runtime owns the clock. A system that needs the same measurement as another system can use the same sample.

## Where a change belongs

| Concern | Owner | Responsibility |
| --- | --- | --- |
| Launch | [main.py](../main.py) | Choose the clock, initialization package, systems package, duration and output root. |
| Desktop setup | [desktop.py](../tools/desktop.py) | The platform shortcuts prepare Python. Only this explicit setup step installs dependencies into the local environment. Verify the supported V1 model before marking it ready. Keep network access out of imports, runtime and tests. |
| Construct the robot | [Workspace/Init/robot.py](../Workspace/Init/robot.py) | Build one bus, uniquely named devices and the context for this run. Choose profiles and calibration. |
| Share observations | [RobotContext](../CoreService/context.py) | Read every registered motor once per frame, update sensors and check health. Pass the context into each system. |
| Schedule and stop | [RobotRuntime](../CoreService/runtime.py) and [Scheduler](../CoreService/scheduler.py) | Register callbacks, order phases, stage writes, stop devices and release subscriptions. |
| Control a joint | [control.py](../Workspace/Systems/control.py) | Give each joint an independent controller. Its `step` owns the control math and any controller memory. Its `setup` wires the objects to the clock. |
| Command a body part | [parts](../Libraries/parts/__init__.py) and [biped.py](../Workspace/Systems/biped.py) | Hip, Knee and Ankle translate anatomical commands into servo targets. They borrow servos and hold no state. All axes are validated before any is staged. |
| Assemble the biped | [BipedalRigidBody](../Libraries/assemblies/bipedal_rigidbody.py) and [BipedConfig](../Libraries/assemblies/config.py) | The body creates the 12 servos for one run and exposes them as parts. The config is immutable and owns topology, limits and search vectors. Neither one advances physics. |
| Read an exported policy | [Policy](../Libraries/microban_policy/policy.py) and [read_bundle](../Libraries/microban_policy/bundle.py) | The export's YAML owns joint order, inputs and rate. Refuse a port the robot cannot supply and never fill it with zeros. The policy knows nothing about servos or time. |
| Drive the joints with a policy | [PolicyController](../Libraries/microban_policy/controller.py) | The only joint writer while mounted. Convert units, move to the start pose, hold targets at the joint limits and count them. |
| Measure real tick time | [timing.py](../CoreService/timing.py) and [benchmark.py](../tools/benchmark.py) | Wall-clock time only, never used for control. The runtime fires one `TickTiming` per tick on `timed`. Nothing slow may run on the control loop. Paced runs give other threads short turns, and the live page is encoded in small pieces, because one long C call still blocks control. The event log has its own thread, and paced runs pause the garbage collector. |
| Send work to the Pi | [run_on_pi.py](../tools/run_on_pi.py) | SSH only. Uploads are named by content and never overwritten. Uses virtual servos. The live server stays on loopback and is reached through a tunnel. |
| Simulate drive losses | [DriveDynamics](../Libraries/equations/calibration_parameters.py) | One instance per joint and session owns its delay line and backlash state. See the [equations](../Libraries/equations/CALIBRATION.md). |
| Observe a joint | [telemetry.py](../Workspace/Systems/telemetry.py) | Subscribe to device events or display a cached sample. Keep display code separate from control decisions. |
| Plot a signal | [Graphs](../Libraries/microban_control/graph.py) | One registry per runtime. Give each graph a unique name and a unit. Bind timestamped signals in setup. The runtime disconnects plot bindings on exit. |
| View a live run | [LiveDashboard](../Libraries/microban_control/dashboard.py) | The launch context owns the optional loopback server. It reads recorder snapshots at display rate and closes after the final report. |
| Device behavior | [Device](../Libraries/microban_control/device.py), [Actuator](../Libraries/microban_control/actuator.py) and [STS3215](../Libraries/microban_control/servo.py) | Device owns sample freshness and faults. Actuator checks motion requests. The model driver converts units and handles registers. |
| Transport | [ServoBus](../Libraries/microban_control/bus.py) | Own request serialization and ID claims. Keep packet and register details behind the driver. |
| Real servo cable | [ServoPort](../Libraries/microban_control/port.py) | Own the open serial device and the message gate. Read-only unless a `MotionPermit` names the servos. Every new kind of message needs an explicit rule and a test that refuses it by default. |
| Choose simulated or real | [connect](../Libraries/microban_control/hardware.py) | Build the servos from their configs. An address in `Hardware` means real. Keep the servo ID in `ServoConfig` only. The runtime and `main.py` do not use it yet. |
| Optional desktop physics | [MuJoCo initializer](../Workspace/Init/mujoco_bench.py) and [microban_sim](../Libraries/microban_sim/README.md) | Connect each motor once to a named hinge. Advance physics only via the transport. The initializer owns bindings, session metadata and teardown. |
| Run evidence | [record_run](../Libraries/microban_control/runlog.py) | Listen to existing device events and write the journal, CSV, summary and HTML report. Own the run's `source` label. Virtual servos are labelled automatically and any other connection must be labelled by the caller. |
| Reuse a saved run | [load_run](../Libraries/microban_control/runreader.py) | Rebuild the typed events from the journal. Read only. A new event kind or payload needs an entry here. |
| Compare a run with MuJoCo | [replay_run](../Libraries/microban_sim/replay.py) | Own one private physics session per call. Read the log, never edit it. Keep the measured motion out of the simulation. [tools/replay.py](../tools/replay.py) is the command line. |
| Simulate the IMU | [MuJoCoSimulation.read_imu](../Libraries/microban_sim/mujoco/engine.py) | Evaluate a private copy of the state. The context's `read_imu` feeds the `IMU` device once per frame. The [initializer](../Workspace/Init/mujoco_bench.py) applies the sensor range. |

Keep dependencies flowing from workspace scripts into services and libraries. The runtime discovers systems at startup. Libraries must be usable without importing the team's active workspace. Put reusable controller classes outside the auto-loaded systems directory. Keep math independent of I/O. Pass dependencies explicitly and avoid global mutable registries.

## Follow one command

1. [Initialization](../Workspace/Init/__init__.py) exposes `build()`. It returns a fresh context for each run. Public Python files directly under `Workspace/Systems` register `setup(ctx, runtime)` in alphabetical order. Imports must have no device, file or scheduler side effects.
2. The runtime reads a healthy frame and fires `on_ready` once. Registration precedes that first read. During setup, `latest` can still be `None`.
3. Each tick reads devices, checks health and runs safety callbacks. Due control callbacks call `step_control()` with a goal in degrees and elapsed seconds. The method validates the goal, reads the cached position, calls the controller and validates the proposed angle.
4. The runtime stages at most one target per motor. A duplicate writer, rejected target, failed mandatory callback or stop request before dispatch cancels that tick's pending writes. After the health recheck, bus writes happen sequentially. If a later write fails, a previous command may already be active.
5. An acknowledged write emits `commanded`. Observers see the frame sampled before dispatch. The simulation clock advances. A later sample can confirm arrival. Preserve this ordering in logs and new systems.
6. After a normal run the runtime reads one final frame. On exit it attempts a stop on each motor, fires `on_shutdown`, closes devices and releases scheduled work. A stop acknowledgement cannot prove a mechanical brake.

Add extra simulated servos through `EXTRA_SERVOS` in the initializer. Each device participates in `ctx.motors`, health checks, recording and shutdown. Resolve a named extra once via `ctx.motor(name)`. Command it only through its own scheduled controller. Keep passive registrations free of implicit target writes.

The [viewer](../Libraries/microban_control/report.html) uses the same payload for rolling snapshots and saved reports. Preserve the device timestamp for each graph point. Keep raw, timestamped custom traces in `graphs.json`. Live mode adds wall-clock pacing to the existing tick loop. The HTTP worker only reads copies and has no control endpoint. Never poll a device or schedule a control update to service a viewer request.

Keep native MuJoCo imports behind the optional desktop setup. The base launch and shared controllers must work without the extra. The bridge listens to `commanded` and `stopped`, verifies acknowledgements in `advance`, then reflects physics into cached virtual registers for the next read. Do not step from a signal, telemetry listener or controller. Keep the single owner of physics time even with several servos. A joint without a calibration profile keeps the losses in its MJCF. `--biped` sets `ctx.body`, which makes [biped.py](../Workspace/Systems/biped.py) the only joint writer. `ctx.knee` and `ctx.ankle` then refer to the right knee pitch and left ankle roll. `--policy` makes the mounted policy the only writer instead. `--free-pelvis` runs the same writer on V1 standing on the floor. Keep supported-pelvis runs separate from full-body gait results. Run tests with and without the optional dependency when changing either path.

The V1 viewer is an observer. Publish one snapshot after each completed integration interval. Keep the native model and data private to the display worker. Never block a tick on rendering. The optional desktop launcher runs only as a script entry point. Importing `control.py` must never spawn a process or open a window.

### Pick the right callback

| Need | API | Failure behavior |
| --- | --- | --- |
| Required check | `runtime.connect_safety(check)` | An exception interrupts the run. Use `request_stop(reason)` for a deliberate stop. |
| Compute a target | `runtime.connect_control(update, hz=50)` | An exception interrupts the run before dispatch. |
| Periodic display | `runtime.connect_stepped(display, hz=2)` | Observer failures are logged. |
| Every master tick | `runtime.stepped.connect(fn)` | Signal listener failures are logged and isolated. |
| One change | A device signal | Keep the listener short. Commands belong in the control phase. |

Scheduled callbacks receive `dt_s`. Integer rates range from 1 Hz to the master frequency. The first interval is nominal. Subsequent intervals use elapsed simulation time, including uneven spacing at rates such as 30 Hz on a 100 Hz clock. Within each phase, lower priority values run first and ties use registration order. Use a named phase and priority for dependencies. Avoid relying on filenames or signal listener order.

## Design a signal

Use [Signal](../Libraries/microban_signals/__init__.py) on the object that owns the change. Check [existing event types](../Libraries/microban_control/events.py) first. If several values travel together, define a frozen, typed record with units, source and simulation timestamp. Its owner publishes it after updating the corresponding public state. Keep signal creation, emission and destruction with that owner.

| Question | Public read or event |
| --- | --- |
| Where is the knee now? | Read `ctx.knee.latest` and handle `None`. A late consumer should read current state as well as subscribing to future changes. |
| Did the joint cross 15°? | Use `sampled.when(predicate, handler)` with a `ServoState`. The first true sample fires and a false sample rearms it. |
| Did the motor acknowledge a target? | `commanded` sends a `Motion`. A `ControlCommand` also carries the goal, controller input, interval and sample time. |
| Is this target part of a stream? | `track_position` sends a `Setpoint`. It has no deadline and no arrival event, and the joint may be measured up to `overtravel_deg` past its limit. The target itself never passes the limit. |
| Has motion finished? | `target_reached` concerns the latest commanded position. An outer loop can issue intermediate positions. Compare feedback with the final goal for task completion. |
| Is a fault still present? | Read `faults`. Use `faulted` and `recovered` for transitions with a `Fault` payload. |
| Why was a command rejected? | `rejected` carries a `Rejection`. Limit violations also fire `limit_hit`. The journal records a limit violation as one `limit` event. |

Signals run synchronously and isolate exceptions. Put required interlocks in the safety phase. Read cached values in callbacks. Calling `poll()` or `get_current_position()` there creates another bus read and can re-enter the listener. Register once per run in `setup`. A device's own signals end when the device closes. If a subscriber can end sooner, retain its connection and disconnect it during teardown. Make cleanup safe to repeat. New services must release any owned resources even on failed startup.

## Profiles and ownership

| Type | Owns | Example |
| --- | --- | --- |
| MotorSpec | model reference values with units | ST-3215-C018 at 12 V, rated and stall torque separately |
| ServoConfig | device ID, name, encoder zero, sign and chosen profile | mirrored leg |
| ActuatorLimitProfile | permitted joint angle interval in degrees | practice or CAD range |
| PIDProfile | optional host-side gains | an offline experiment |
| ActuatorControlProfile | joint limits, PID option, target tolerance and deadline | motion policy |
| MonitorProfile | maximum sample age and optional thresholds | detect stale or overloaded devices |
| ActuatorProfile | named control profile plus monitoring, model and calibration data | a reusable preset |
| CalibrationProfile | simulated delay, gains, damping, friction and backlash | one joint of the biped |
| BipedConfig | the 12 servo configurations in canonical order | one CMA-ES candidate |
| EncoderProfile | counts per turn, zero and sign | absolute joint angle |
| IMUProfile | frame name, axis biases and measurement ranges | body-frame telemetry |

Keep [profiles](../Libraries/microban_control/profiles.py) immutable. Two devices may share a preset. Each needs its own [configuration](../Libraries/microban_control/config.py), feedback and controller state. The host controller returns an absolute angle in joint degrees. Keep raw ticks, mounting sign and encoder zero inside the conversion layer.

## Evidence and limits

The [FEETECH C018 model page](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/) distinguishes rated torque from peak stall torque. The [datasheet, p. 4](https://www.feetechrc.com/Data/feetechrc/upload/file/20240507/6385067068652648096680943.pdf#page=4) lists the onboard PID. Those figures are metadata. A load reading cannot establish shaft torque. No EEPROM writes or real PID calibration are planned.

The [signal API](https://data-oriented-house.github.io/LemonSignal/classes/signal.html) and [connection lifecycle](https://data-oriented-house.github.io/LemonSignal/classes/connection.html) inspired the Python signal utility. The local implementation uses a single typed payload and synchronous callbacks.

The bench uses virtual IDs 1 and 2. The biped uses the team's proposed IDs, 11–16 on the left and 21–26 on the right. Its calibration values are unmeasured. The encoder mirrors knee ticks. The IMU receives a stationary sample unless the simulator has a body to measure. These are simulated inputs. The optional [Velxio check](../tools/check_velxio.py) uses a separate local project. Its split UART, automatic torque enable, estimated current and fixed temperature belong to that specific chip simulation. Keep software thresholds and physical validation results separate.
