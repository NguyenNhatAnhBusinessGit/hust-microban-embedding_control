"""Run the workspace from VS Code with F5 or from the terminal with python main.py."""

from pathlib import Path

from CoreService import RobotRuntime


def main() -> None:
    runtime = RobotRuntime(frequency=100, simulation=True)
    runtime.load_init("Workspace.Init")
    runtime.load_systems("Workspace.Systems")
    folder = runtime.start(seconds=5, root=Path(__file__).resolve().parent / "runs")
    print("Report", (folder / "report.html").as_uri())


if __name__ == "__main__":
    main()
