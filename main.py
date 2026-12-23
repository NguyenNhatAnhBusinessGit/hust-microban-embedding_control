"""Run the workspace from VS Code with F5 or from the terminal with python main.py."""

import argparse
import webbrowser
from contextlib import nullcontext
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
    args = parser.parse_args()
    runtime = RobotRuntime(frequency=100, simulation=True)
    runtime.load_init("Workspace.Init")
    runtime.load_systems("Workspace.Systems")
    with LiveDashboard() if args.live else nullcontext(None) as live:
        if live is not None:
            print("Live telemetry", live.url, flush=True)
            if not args.no_browser:
                webbrowser.open(live.url)
            # Give the viewer a chance to catch the first step response.
            live.wait_for_viewer(timeout=10)
        folder = runtime.start(
            seconds=args.seconds, root=Path(__file__).resolve().parent / "runs", live=live
        )
    print("Report", (folder / "report.html").as_uri())


if __name__ == "__main__":
    main()
