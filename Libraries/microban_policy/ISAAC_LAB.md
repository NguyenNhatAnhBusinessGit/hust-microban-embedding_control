# Export a policy from Isaac Lab

What a policy must look like so this project can load it. Follow this **before training**, because most of it cannot be changed afterwards. Checked against the Isaac Lab 3.1 source. No real export has been loaded yet.

## Requirements

| Setting | Use |
| --- | --- |
| Isaac Lab | 3.x, manager-based task, exported with [LEAPP](https://isaac-sim.github.io/IsaacLab/v3.1.0/source/policy_deployment/05_leapp/exporting_policies_with_leapp.html) as ONNX (the default) |
| Robot name in the scene | `robot` |
| Joints | Exactly the 12 below, same names. Any order |
| Action | One `JointPositionActionCfg` for all 12 joints. No torque or speed action |
| Policy rate | A whole number that divides 100, such as 50 Hz (`sim.dt = 0.005`, `decimation = 4`) |
| Walking command | Named `base_velocity`: x, y and yaw rate. Optional |

## Observations the policy may use

| Observation term | Allowed |
| --- | --- |
| `base_ang_vel`, `projected_gravity` | Yes. From the IMU |
| `joint_pos_rel`, `joint_vel_rel` | Yes |
| `last_action` | Yes. The export carries it |
| `generated_commands` with `base_velocity` | Yes |
| `base_lin_vel` | **No.** The robot cannot measure it |
| `height_scan`, contact, foot or camera terms | **No** |
| Other commands, such as a head pose | **No** |

This applies to the group the **policy** uses. A separate critic group may use anything, because it is not exported.

**`base_lin_vel` is in the standard walking tasks.** Remove it with `env.observations.policy.base_lin_vel=null`. Give the same `env.` options to `train`, `play` and `leapp export`, or the export no longer matches the network.

## Joints

Limits in deg, rounded. Isaac Lab uses rad. Zero is the straight standing pose of V1.

| Joint | Limits |
| --- | --- |
| `R_J1_Hip_Yaw` | -35.0 to 30.6 |
| `R_J2_Hip_Roll` | -25.0 to 13.3 |
| `R_J3_Hip_Pitch` | -38.0 to 27.3 |
| `R_J4_Knee_Pitch` | 0 to 77.0 |
| `R_J5_Ankle_Pitch` | -35.0 to 4.4 |
| `R_J6_Ankle_Roll` | -25.0 to 25.0 |
| `L_J1_Hip_Yaw` | -30.6 to 35.0 |
| `L_J2_Hip_Roll` | -13.3 to 25.0 |
| `L_J3_Hip_Pitch` | -38.0 to 27.3 |
| `L_J4_Knee_Pitch` | 0 to 77.0 |
| `L_J5_Ankle_Pitch` | -35.0 to 4.4 |
| `L_J6_Ankle_Roll` | -25.0 to 25.0 |

The robot model is [assembled.xml](../microban_sim/mujoco/v1/assembled.xml). Isaac Lab converts MJCF to USD with `scripts/tools/convert_mjcf.py`.

## After the export

1. Copy the exported folder to `policies/NAME`. It holds one `.yaml`, one `.onnx` and usually one `.safetensors`.
2. Add `start_pose.json` with the default joint angles used in training (`init_state.joint_pos`), in rad, for all 12 joints. See [the dummy's file](../../policies/dummy_v1/start_pose.json).
3. Run it with `python main.py --policy policies/NAME --viewer --free-pelvis`.

The real servos ignore the stiffness and damping of the training actuators. A run warns when they differ from the [calibration](../equations/CALIBRATION.md) by more than 10%.
