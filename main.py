"""Run the workspace from VS Code with F5 or from the terminal with python main.py."""

import argparse
import os
import sys
import time
import webbrowser
from contextlib import ExitStack
from pathlib import Path

from microban_control import LiveDashboard

from CoreService import RobotRuntime


def ensure_viewer_python() -> None:
    """Re-enter the CLI once with MuJoCo's Cocoa launcher on macOS."""
    if sys.platform != "darwin" or os.environ.get("MJPYTHON_BIN"):
        return
    launcher = Path(sys.executable).with_name("mjpython")
    if not launcher.is_file():
        raise FileNotFoundError("Missing mjpython. Run Start V1.command to install MuJoCo.")
    os.execv(str(launcher), [str(launcher), *sys.argv])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="Watch the simulation in a browser")
    parser.add_argument(
        "--no-browser", action="store_true", help="Print the URL without opening a tab"
    )
    parser.add_argument(
        "--seconds", type=float, help="Duration in seconds (5 normally, 30 in the V1 viewer)"
    )
    parser.add_argument(
        "--viewer", action="store_true", help="Open supported V1 in 3D with live telemetry"
    )
    parser.add_argument("--mujoco", action="store_true", help="Use the optional MuJoCo joint bench")
    parser.add_argument("--model", type=Path, help="Trusted MJCF override for --mujoco or --viewer")
    parser.add_argument("--delay-ms", type=int, default=0, help="Simulated MuJoCo command delay")
    args = parser.parse_args()
    if args.viewer:
        try:
            ensure_viewer_python()
        except OSError as exc:
            parser.error(str(exc))
        args.mujoco = args.live = True
    if args.seconds is None:
        args.seconds = 30 if args.viewer else 5
    if not args.mujoco and (args.model is not None or args.delay_ms):
        parser.error("--model and --delay-ms require --mujoco or --viewer")
    runtime = RobotRuntime(frequency=100, simulation=True)
    with ExitStack() as stack:
        label = "Workspace control"
        if args.mujoco:
            from Workspace.Init.mujoco_bench import mujoco_bench

            try:
                sim = stack.enter_context(
                    mujoco_bench(
                        runtime, model=args.model, delay_ms=args.delay_ms, supported_v1=args.viewer
                    )
                )
            except (ImportError, ValueError, OSError) as exc:
                parser.error(str(exc))
            label = f"MuJoCo / {args.delay_ms} ms command delay"
            if args.viewer:
                label = f"Supported V1 / {args.delay_ms} ms command delay"
                window = sim.open_viewer()

                def check_window(dt_s: float) -> None:
                    if window.closed:
                        runtime.request_stop("Viewer closed")

                runtime.connect_stepped(check_window)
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
        if args.viewer:
            # Startup only. Do not lose the initial step response during GL setup.
            window.wait_ready()
            time.sleep(1)
        folder = runtime.start(
            seconds=args.seconds,
            root=Path(__file__).resolve().parent / "runs",
            live=live,
            label=label,
        )
    print("Report", (folder / "report.html").as_uri())


if __name__ == "__main__":
    main()
