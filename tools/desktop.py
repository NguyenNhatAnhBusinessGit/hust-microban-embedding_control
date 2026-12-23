"""Set up the checkout's desktop environment and launch V1 on explicit request."""

from __future__ import annotations

import argparse
import hashlib
import platform
import subprocess
import sys
from importlib.util import find_spec
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ENV = ROOT / ".venv"
READY = ENV / ".microban-desktop"
EXTRAS = ".[mujoco,serial,dev]"


def fingerprint() -> str:
    """Invalidate the local stamp on a new checkout, Python or dependency declaration."""
    digest = hashlib.sha256((ROOT / "pyproject.toml").read_bytes())
    digest.update(f"{ROOT}|{sys.version}|{EXTRAS}".encode())
    return digest.hexdigest()


def run(*args: str) -> None:
    subprocess.run([sys.executable, *args], cwd=ROOT, check=True)


def verify_model() -> None:
    """Compile the actual V1 bundle without opening windows or loading controllers."""
    from microban_sim import setup_mujoco

    with setup_mujoco(supported_v1=True) as sim:
        model = sim.get_model()
        if (model.nu, model.nmesh) != (12, 34):
            raise RuntimeError("Incomplete V1 model")
        sim.step()
    print("V1 ready. Verified 12 actuators and 34 meshes.")


def setup(*, refresh: bool) -> None:
    if sys.prefix == sys.base_prefix or Path(sys.prefix).resolve() != ENV.resolve():
        raise RuntimeError("Use the Start V1 file in the repository root to create a local .venv.")
    if not (
        (3, 10) <= sys.version_info[:2] <= (3, 13)
        and platform.python_implementation() == "CPython"
        and sys.maxsize > 2**32
    ):
        raise RuntimeError(
            "V1 needs 64-bit CPython 3.10-3.13. Rename .venv and restart to set up Python 3.13."
        )
    stamp = fingerprint()
    if (
        not refresh
        and READY.is_file()
        and READY.read_text(encoding="utf-8") == stamp
        and all(
            find_spec(name)
            for name in ("microban_sim", "mujoco", "serial", "mypy", "ruff", "wasmtime")
        )
    ):
        return

    print("Installing V1 simulation, serial support and developer tools in .venv...", flush=True)
    if find_spec("pip") is None:
        run("-m", "ensurepip")
    run("-m", "pip", "install", "--disable-pip-version-check", "-e", EXTRAS)
    run("-m", "pip", "check")
    if sys.platform == "darwin" and not (ENV / "bin/mjpython").is_file():
        raise RuntimeError("Missing mjpython. Check the MuJoCo installation in .venv.")
    # Use a fresh interpreter so editable packages and new dependencies are visible.
    run("-c", "from tools.desktop import verify_model; verify_model()")
    READY.write_text(stamp, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--install-only", action="store_true", help="Refresh and verify without a GUI"
    )
    args, viewer_args = parser.parse_known_args()
    try:
        setup(refresh=args.install_only)
        if not args.install_only:
            print("Opening the V1 viewer and live telemetry...", flush=True)
            run("main.py", "--viewer", *viewer_args)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"V1 could not start. {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
