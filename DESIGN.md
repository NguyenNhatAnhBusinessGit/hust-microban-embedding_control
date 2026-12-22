# embedding_control • implementation plan

Keep one shared bus, separate calibrated joints and a simulation-first boundary.
The first consumer is the Pi 5 practice project with virtual IDs 1 and 2.
An actuator remains useful without an STS packet format. A future rigid body
can own a group of devices and listen to one stream of events.

## Profiles and ownership

| Type | Owns | Example |
| --- | --- | --- |
| MotorSpec | model reference values with units | ST-3215-C018 at 12 V, rated and stall torque separately |
| ServoConfig | device ID, name, encoder zero, sign and chosen profile | mirrored leg |
| ActuatorLimitProfile | permitted joint angle interval in degrees | practice or CAD range |
| PIDProfile | optional host-side gains | an offline experiment |
| ActuatorControlProfile | joint limits, PID option, target tolerance and deadline | motion policy |
| MonitorProfile | maximum sample age and optional thresholds | detect stale or overloaded devices |
| ActuatorProfile | named control profile plus monitoring and model data | a reusable preset |
| EncoderProfile | counts per turn, zero and sign | absolute joint angle |
| IMUProfile | frame name, axis biases and measurement ranges | body-frame telemetry |

## Implementation order

1. Build a typed, independent signal package. Follow the [LemonSignal signal API](https://data-oriented-house.github.io/LemonSignal/classes/signal.html) and [connection lifecycle](https://data-oriented-house.github.io/LemonSignal/classes/connection.html). Use Python naming, one typed payload, synchronous callbacks and an awaitable next event. No Roblox runtime or copied Luau source.
2. Validate immutable profiles. Centralize sample timestamps, faults, recovery and logging. Keep observations, events and controller memory out of shared configuration.
3. Put the motion checks in Actuator. Keep STS registers and encoder conversion at the implementation boundary. Validate frames over a fake transport before providing an optional adapter for an already-open simulated serial stream.
4. Add standalone encoder and IMU objects, group events, replaceable control logic and an offline demo with time series and fault injection.
5. Exercise listener lifetime, unit conversion, rejected commands, communication failures, independent motors, sensor faults, fresh recovery and logging. Check typing, tests and an installed wheel with no device attached.

## Evidence and limits

The [FEETECH C018 model page](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/) distinguishes rated torque from peak stall torque. The [datasheet, p. 4](https://www.feetechrc.com/Data/feetechrc/upload/file/20240507/6385067068652648096680943.pdf#page=4) lists the onboard PID. Those figures are metadata. A load reading cannot establish shaft torque. No EEPROM writes or real PID calibration are planned.

Use the local Velxio-STS3215/chip.c and checks/linux-terminal.txt as the simulator wire contract. Its split UART, position write auto-enable, current estimate and fixed temperature belong to this specific simulation. The practice joint limits are software examples. Validate any physical joint and its adapter separately.
