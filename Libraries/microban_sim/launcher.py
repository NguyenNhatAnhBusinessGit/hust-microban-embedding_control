"""Launch the desktop workspace in a separate process without waiting for its run."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from microban_control.profiles import positive


def open_interface(
    *, workspace: Path | str = ".", model: Path | str | None = None, seconds: float = 30
) -> subprocess.Popen[bytes]:
    """Start the V1 viewer and telemetry once from a shell or notebook.

    The child owns its simulation. Close its viewer to stop and save the report.
    Existing simulation owners can attach sim.open_viewer() instead.
    """
    positive(seconds)
    root = Path(workspace).resolve()
    if not (root / "Workspace/Systems/control.py").is_file() or not (root / "main.py").is_file():
        raise FileNotFoundError("Pass workspace=path to the embedding_control checkout")
    args = [sys.executable, "-u", "main.py", "--viewer", "--seconds", str(seconds)]
    if model is not None:
        args.extend(["--model", str(Path(model).resolve())])
    return subprocess.Popen(args, cwd=root)
