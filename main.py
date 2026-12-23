"""Run the workspace from VS Code with F5 or from the terminal with python main.py."""

import argparse
import webbrowser
from contextlib import ExitStack
from pathlib import Path

from microban_control import LiveDashboard

from CoreService import RobotRuntime


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="Watch the simulation in a browser")
    parser.add_argument(
        "--no-browser", action="store_true", help="Print the URL without opening a tab"
    )
    parser.add_argument("--seconds", type=float, default=5, help="Simulation duration (default 5)")
    parser.add_argument("--mujoco", action="store_true", help="Use the optional MuJoCo joint bench")
    parser.add_argument("--model", type=Path, help="Trusted MJCF file for --mujoco")
    parser.add_argument("--delay-ms", type=int, default=0, help="Simulated MuJoCo command delay")
    args = parser.parse_args()
    if not args.mujoco and (args.model is not None or args.delay_ms):
        parser.error("--model and --delay-ms require --mujoco")
    runtime = RobotRuntime(frequency=100, simulation=True)
    with ExitStack() as stack:
        label = "Workspace control"
        if args.mujoco:
            from Workspace.Init.mujoco_bench import mujoco_bench

            try:
                stack.enter_context(mujoco_bench(runtime, model=args.model, delay_ms=args.delay_ms))
            except (ImportError, ValueError, OSError) as exc:
                parser.error(str(exc))
            label = f"MuJoCo / {args.delay_ms} ms command delay"
            print(label, "| offline simulation | electrical readings are placeholders")
        else:
            runtime.load_init("Workspace.Init")
        runtime.load_systems("Workspace.Systems")
        live = stack.enter_context(LiveDashboard()) if args.live else None
        if live is not None:
            print("Live telemetry", live.url, flush=True)
            if not args.no_browser:
                webbrowser.open(live.url)
            # Give the viewer a chance to catch the first step response.
            live.wait_for_viewer(timeout=10)
        folder = runtime.start(
            seconds=args.seconds,
            root=Path(__file__).resolve().parent / "runs",
            live=live,
            label=label,
        )
    print("Report", (folder / "report.html").as_uri())


if __name__ == "__main__":
    main()
