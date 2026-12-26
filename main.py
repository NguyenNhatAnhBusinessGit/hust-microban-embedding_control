"""Run the workspace from VS Code with F5 or from the terminal with python main.py."""

import argparse
import os
import sys
import time
import webbrowser
from contextlib import ExitStack
from pathlib import Path

from assemblies import BipedConfig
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
    parser.add_argument(
        "--biped", action="store_true", help="Control all 12 joints on supported V1"
    )
    parser.add_argument(
        "--no-physics",
        action="store_true",
        help="Run the 12 joints without MuJoCo, such as on the Pi (implies --biped)",
    )
    parser.add_argument(
        "--biped-config", type=Path, help="Load custom biped JSON (implies --biped)"
    )
    parser.add_argument(
        "--free-pelvis",
        action="store_true",
        help="Let V1 stand on the floor with a simulated IMU (implies --biped)",
    )
    parser.add_argument(
        "--policy", type=Path, help="Drive the 12 joints with an exported policy (implies --biped)"
    )
    parser.add_argument("--model", type=Path, help="Trusted MJCF override for --mujoco or --viewer")
    parser.add_argument(
        "--delay-ms", type=int, help="Override simulated command delay for all joints"
    )
    parser.add_argument(
        "--backlash-deg", type=float, help="Override full reversal width for --biped"
    )
    args = parser.parse_args()
    if args.biped_config is not None or args.free_pelvis or args.policy is not None:
        args.biped = True
    if args.no_physics and (args.viewer or args.mujoco or args.free_pelvis or args.model):
        parser.error("--no-physics has no MuJoCo model to show or stand up")
    if args.no_physics and (args.delay_ms is not None or args.backlash_deg is not None):
        parser.error("--delay-ms and --backlash-deg need MuJoCo")
    if args.no_physics:
        args.biped = True
    elif args.biped:
        args.mujoco = True
    elif args.backlash_deg is not None:
        parser.error("--backlash-deg requires --biped")
    if args.viewer:
        try:
            ensure_viewer_python()
        except OSError as exc:
            parser.error(str(exc))
        args.mujoco = args.live = True
    if args.seconds is None:
        args.seconds = 30 if args.viewer else 5
    if not args.mujoco and (args.model is not None or args.delay_ms is not None):
        parser.error("--model and --delay-ms require --mujoco, --biped or --viewer")
    runtime = RobotRuntime(frequency=100, simulation=True)
    if args.policy is not None:
        from microban_policy import Policy

        try:
            runtime.mount_policy(Policy.load(args.policy))
        except (ImportError, ValueError, OSError) as exc:
            parser.error(str(exc))
    with ExitStack() as stack:
        label = "Workspace control"
        if args.mujoco:
            from Workspace.Init.mujoco_bench import DEFAULT_BIPED, mujoco_bench

            try:
                config = (
                    BipedConfig.load(args.biped_config or DEFAULT_BIPED) if args.biped else None
                )
                if config is not None:
                    config = config.with_overrides(
                        delay_ms=args.delay_ms, backlash_deg=args.backlash_deg
                    )
                sim = stack.enter_context(
                    mujoco_bench(
                        runtime,
                        model=args.model,
                        delay_ms=0 if config else (args.delay_ms or 0),
                        supported_v1=args.viewer,
                        biped=config,
                        free_pelvis=args.free_pelvis,
                    )
                )
            except (ImportError, ValueError, OSError) as exc:
                parser.error(str(exc))
            label = f"MuJoCo / {args.delay_ms or 0} ms command delay"
            if args.biped:
                support = "Free-standing" if args.free_pelvis else "Supported"
                label = f"{support} V1 / 12 simulated drives"
                if runtime.policy is not None:
                    label += f" / policy {runtime.policy.spec.name}"
            elif args.viewer:
                label = f"Supported V1 / {args.delay_ms or 0} ms command delay"
            if args.viewer:
                window = sim.open_viewer()

                def check_window(dt_s: float) -> None:
                    if window.closed:
                        runtime.request_stop("Viewer closed")

                runtime.connect_stepped(check_window)
            print(label, "| offline simulation | electrical readings are placeholders")
        elif args.no_physics:
            from Workspace.Init.biped import DEFAULT_BIPED, build_biped

            try:
                config = BipedConfig.load(args.biped_config or DEFAULT_BIPED)
            except (ValueError, OSError) as exc:
                parser.error(str(exc))
            runtime.load_init(lambda: build_biped(config))
            label = "12 virtual servos without physics"
            if runtime.policy is not None:
                label += f" / policy {runtime.policy.spec.name}"
            print(label)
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
