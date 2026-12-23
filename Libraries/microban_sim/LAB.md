# Two days · From a feedback policy to a deployment rehearsal

Two hours per day. The embedding teammate can run the [bench](../../README.md#run-the-controller-against-mujoco) independently at home. The simulation pair owns the experiments below. Keep the starter controller in a clean checkout and try the changes on a working branch.

## Day 1 · Train and save a simple policy

| Minutes | Integration lead | Simulation partner |
| --- | --- | --- |
| 0–20 | Trace one goal through the command signal, actuator and encoder. | Run `python main.py --mujoco --seconds 1`. Save the baseline run ID. |
| 20–45 | Define the policy interface in [control.py](../../Workspace/Systems/control.py). Use angle, goal and elapsed seconds. Return an absolute joint angle. | Prepare a table with run ID, parameters, final errors, RMSE, clipping time and faults for each motor. |
| 45–100 | Implement the rule below in `JointStepController.step` and load the two parameters from a small file. | Try nine parameter pairs at 0 ms delay with the same starting pose and one-second horizon. |
| 100–120 | Save the chosen parameters, units, 50 Hz rate and code revision. | Reload the policy in a fresh process and check that the trace repeats. |

Use direct policy search to learn how training, saving and inference fit together. This first experiment needs no neural network.

```text
change = clip(k * (goal_deg - measured_deg), -rate_deg_s * dt_s, rate_deg_s * dt_s)
target_deg = measured_deg + change
```

For the simulation exercise try k in {0.5, 0.75, 1.0} and rate in {60, 120, 180} degrees per second. Use the same pair on both joints. Keep individual controller state separate. Proposed scoring first rejects faults or a final error above 1° on either joint. Then minimize total clipped time and break ties with mean angle RMSE. Report both metrics even if they disagree. Keep the baseline if none improves the agreed score. These settings are only for offline experiments.

## Day 2 · Deploy in software and rehearse calibration

| Minutes | Integration lead | Simulation partner |
| --- | --- | --- |
| 0–30 | Load the frozen policy on a second checkout. Check names, signs, input order, units and rate. | Compare the same observations and output targets against the saved run. |
| 30–65 | Repeat with `--delay-ms 0`, `--delay-ms 20` and `--delay-ms 40`. | Compare the starter and learned policy at each delay. Log tracking error, overshoot, clipping and faults. |
| 65–100 | Prepare a blind trace using an approved recorded bench test or a hidden simulated delay. Supply only sent commands and feedback. | Estimate the delay by matching command and response timing to the candidate simulations. Reserve a second movement for validation. |
| 100–120 | Try a different movement, such as a smaller knee target and an opposite ankle target. | Compare the original and fitted predictions against the held-out feedback. Report the error in degrees and what still needs measuring. |

Use actual command times from `events.jsonl`, feedback from `samples.csv` and clipping totals from `mujoco.json`. Hide the metadata, file names and delayed-target graph during the blind test. For a first synthetic exercise use the unchanged controller with fixed step targets so all delay cases receive the same commands.

For physical calibration, replay the recorded command sequence and timestamps on a model of the matching fixture. A feedback policy can issue different commands after a delay. A recorded-command replayer is a follow-up exercise. Record orientation, zero, voltage and load. Synthetic delay recovery checks the method only.

**Finish with one policy file, one comparison table and a decision on the next measurement.** The full 12-joint walking task needs a separate environment with body observations, contacts and fall checks. Keep the existing 100 Hz gait as the walking reference. This exercise covers deployment in simulation only.
