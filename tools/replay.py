"""Replay a saved run in MuJoCo and report how far the simulation is from the log.

python -m tools.replay runs/RUN_ID --delay-ms 15
"""

import argparse
from collections.abc import Sequence
from dataclasses import replace
from pathlib import Path
from typing import get_args

from assemblies import BipedConfig
from microban_control import load_run
from microban_sim import Rig, recorded_calibrations, replay_run


def main(argv: Sequence[str] | None = None) -> Path:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("run", type=Path, help="Saved run folder")
    parser.add_argument(
        "--rig", choices=get_args(Rig), help="How the robot was mounted, if the log does not say"
    )
    parser.add_argument("--config", type=Path, help="Biped JSON with the calibration to try")
    parser.add_argument("--delay-ms", type=float, help="Try this command delay on every joint")
    parser.add_argument("--backlash-deg", type=float, help="Try this backlash on every joint")
    parser.add_argument("--start", type=float, help="Window start in log seconds")
    parser.add_argument("--end", type=float, help="Window end in log seconds")
    args = parser.parse_args(argv)
    try:
        run = load_run(args.run)
        profiles = recorded_calibrations(run)
        if args.config is not None:
            profiles |= BipedConfig.load(args.config).calibrations
        changes = {"delay_ms": args.delay_ms, "backlash_deg": args.backlash_deg}
        changes = {name: value for name, value in changes.items() if value is not None}
        result = replay_run(
            run,
            rig=args.rig,
            calibrations={name: replace(p, **changes) for name, p in profiles.items()},
            start_s=args.start,
            end_s=args.end,
        )
        folder = result.save()
    except (ImportError, ValueError, OSError) as exc:
        parser.error(str(exc))
    print(f"{run.label} | recorded as {run.source} | {result.rig} rig")
    print(f"Replayed {result.start_s:.3f} to {result.end_s:.3f} s. Mean and largest error")
    for name, c in result.angles_deg.items():
        print(f"  {name:18} {c.mean_error:8.3f} {c.max_error:8.3f} deg")
    for axis, c in result.gyro_rad_s.items():
        print(f"  body rotation {axis:4} {c.mean_error:8.4f} {c.max_error:8.4f} rad/s")
    print(f"All joints {result.angle_error_deg:.3f} deg")
    if result.gyro_error_rad_s is not None:
        print(f"Body rotation {result.gyro_error_rad_s:.4f} rad/s")
    print("Report", (folder.resolve() / "report.html").as_uri())
    return folder


if __name__ == "__main__":
    main()
