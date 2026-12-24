# Calibration parameters and the drive equation

Every simulated joint has one [CalibrationProfile](calibration_parameters.py). MuJoCo and the servo model read their latency, gains, losses and backlash from it. **No value here has been measured on hardware.** The defaults keep the frozen V1 assumptions, with delay and backlash at zero until you set them.

## Parameters

| Field | Unit | Default | Meaning | Applied by |
| --- | --- | ---: | --- | --- |
| `delay_ms` | ms | 0 | Command latency after the servo acknowledges | `DriveDynamics` |
| `backlash_deg` | ° | 0 | Full width of the play on a reversal | `DriveDynamics` |
| `kp_nm_rad` | N·m/rad | 16.758 | Position gain | `DriveDynamics` |
| `kd_nm_s_rad` | N·m·s/rad | 0.1313 | Velocity gain | `DriveDynamics` |
| `damping_nm_s_rad` | N·m·s/rad | 0.06 | Passive viscous loss | MuJoCo `dof_damping` |
| `friction_nm` | N·m | 0.02 | Passive Coulomb friction, including stiction | MuJoCo `dof_frictionloss` |

Values must be finite and nonnegative. Delay is at most 1000 ms.

## Equations

`DriveDynamics.step()` runs once per physics step `dt` for each joint, in this order. `q` is the joint angle and `b` is `backlash_deg`.

```text
latency     q_d[k] = q_cmd[k − n]                              n = ceil(delay_ms / dt)
backlash    q_e[k] = clamp(q_e[k−1], q_d[k] − b/2, q_d[k] + b/2)
servo       τ_req  = Kp (q_e − q) − Kd q̇
torque cap  τ_cap  = min(τ_rated, τ_stall · max(0, 1 − sign(τ_req) q̇ / ω_0))
applied     τ      = clamp(τ_req, −τ_cap, τ_cap)
```

MuJoCo then integrates the whole body, where `D` is `damping_nm_s_rad` and `F` is `friction_nm`.

```text
M(q) q̈ + c(q, q̇) = τ − D q̇ − τ_friction + τ_contact          |τ_friction| ≤ F
```

The rated and stall torque come from the C018 motor data. The no-load speed `ω_0` is 4.71 rad/s. The V1 physics step is 0.5 ms, so a delay takes effect in 0.5 ms increments.

A stop clears the delay line and the backlash state. The next command starts from the observed pose.

## From one joint to the whole robot

```text
default_bipedal_configurations.json → BipedConfig → BipedalRigidBody
                                                     ├─ right / left Leg
                                                     │   ├─ Hip    yaw, roll, pitch   set_pose, turn
                                                     │   ├─ Knee   pitch              flex, extend
                                                     │   └─ Ankle  pitch, roll        set_pose, level
                                                     └─ 12 × STS3215   limits + calibration
```

The [default configuration](../../Workspace/Dictionaires/default_bipedal_configurations.json) sets shared values under `calibration`. Give a joint its own values inside its row. Anything you leave out keeps the shared value.

```json
"R_J4_Knee_Pitch": {"id": 24, "limits_rad": [0.0, 1.3439], "calibration": {"backlash_deg": 0.8}}
```

Joint limits match the V1 model. IDs follow the team's proposed map, 11–16 on the left and 21–26 on the right. `zero_ticks` and `direction` are placeholders until each servo is mounted. Only `L_J6_Ankle_Roll` is mirrored, carried over from the two-servo bench. These two settings cancel out in simulation.

## Run it

```powershell
.\.venv\Scripts\python.exe main.py --biped --viewer --delay-ms 15 --backlash-deg 0.8 --seconds 10
```

`--delay-ms` and `--backlash-deg` override all 12 joints. Use `--biped-config PATH` for your own JSON. Edit the motion in [biped.py](../../Workspace/Systems/biped.py). Compare **Target after delay**, **Target after backlash** and **Requested torque** in the report. `drives.csv` holds the same values for every joint at each 100 Hz tick.

## Search parameters for CMA-ES

`BipedConfig` converts to and from a flat vector in physical units. Decoding returns a new configuration and leaves the original unchanged.

| Mode | Values | Order |
| --- | ---: | --- |
| `pilot` | 4 | delay, Kp, damping, friction, each shared by all joints |
| `expanded` | 49 | one shared delay, then Kp, damping, friction and backlash for each joint |

```python
from assemblies import BipedConfig
from microban_sim import DriveSample, setup_mujoco

base = BipedConfig.load("Workspace/Dictionaires/default_bipedal_configurations.json")
trial = base.with_vector([12.0, 15.0, 0.05, 0.03])

trace: list[DriveSample] = []
with setup_mujoco(supported_v1=True, calibrations=trial.calibrations) as sim:
    sim.stepped.connect(trace.append)
    for joint in trial.calibrations:
        sim.set_target_deg(joint, 0.0)
    sim.set_target_deg("R_J4_Knee_Pitch", 20.0)
    for _ in range(50):
        sim.step(0.01)
```

Create one session per candidate so no delay or backlash state carries over. To compare a candidate with a log, pass `trial.calibrations` to [replay_run](../microban_sim/README.md#replay-a-saved-run). It returns the joint error and the body rotation error separately. The optimizer, search bounds and the scales that combine both errors into one score are the next step and are not in this repository yet.

`kd_nm_s_rad` stays fixed in both modes. Below the torque cap, Kd and damping slow the joint in almost the same way, so encoder data alone can hardly separate them.

## Limits of the model

- Backlash acts on the command. It reproduces the lost motion on a reversal, but the joint stays stiffly held inside the gap. A real gearbox lets the link move freely there.
- Latency applies to commands only. Encoder readings arrive without added delay.
- `--biped` fixes the pelvis above the floor. Use `--free-pelvis` or `setup_mujoco(free_v1=True)` for a robot that stands on the floor with a simulated IMU.
