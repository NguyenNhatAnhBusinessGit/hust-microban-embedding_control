"""Send a policy to the Pi, time it there on virtual servos and bring the report back.

    python -m tools.run_on_pi --policy policies/dummy_v1

The live page opens in this computer's browser through SSH. Nothing on the Pi is opened
to the network, and no servo port is used. The Pi needs this project in PROJECT with its
.venv, and SSH access by key.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import os
import re
import shutil
import socket
import subprocess
import tarfile
import webbrowser
from collections.abc import Sequence
from pathlib import Path
from urllib.parse import unquote, urlsplit

from microban_control import Graphs

from Workspace.Init.biped import build_biped

ROOT = Path(__file__).resolve().parents[1]
PROJECT = "embedding_control"  # In the home folder of the Pi's user.
UPLOADS = ".local/policies"  # Ignored by Git.
_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]*")
_SUFFIXES = (".yaml", ".yml", ".onnx", ".safetensors", ".json")
MAX_REPORT_BYTES = 2_000_000_000


class PiError(RuntimeError):
    """The Pi refused or could not be reached. The message says what to do."""


def _ssh_program() -> str:
    windows = Path(os.environ.get("SystemRoot", r"C:\Windows")) / "System32/OpenSSH/ssh.exe"
    found = str(windows) if windows.is_file() else shutil.which("ssh")
    if found is None:
        raise PiError("SSH is not installed on this computer")
    return found


class Pi:
    def __init__(self, host: str) -> None:
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._@-]*", host):
            raise PiError(f"Not a valid host name: {host}")
        self.host = host
        self._base = [_ssh_program(), "-o", "BatchMode=yes", "-o", "ConnectTimeout=8"]

    def command(self, script: str, *options: str) -> list[str]:
        return [*self._base, *options, self.host, f"cd ~/{PROJECT} && {script}"]

    def run(self, script: str, data: bytes = b"") -> bytes:
        done = subprocess.run(self.command(script), input=data, capture_output=True)
        if done.returncode == 255:
            raise PiError(
                f"Cannot reach {self.host}. Check that it is on and connected to Wi-Fi.\n"
                + done.stderr.decode(errors="replace").strip()
            )
        if done.returncode:
            raise PiError(done.stderr.decode(errors="replace").strip() or f"Failed: {script}")
        return done.stdout


def check_policy(folder: Path) -> None:
    """Refuse here what the Pi would refuse, before anything is sent."""
    from microban_policy import Policy, PolicyController

    PolicyController(Policy.load(folder), build_biped(), frequency=100, graphs=Graphs())


def pack(folder: Path) -> tuple[str, bytes]:
    """The policy files as a tar, and a name that changes when any of them does."""
    name = folder.resolve().name
    if not _NAME.fullmatch(name):
        raise PiError(f"Rename the folder {name!r}. Use letters, digits, dot, dash or underscore")
    digest = hashlib.sha256()
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as tar:
        for path in sorted(folder.iterdir()):
            if not path.is_file() or path.suffix not in _SUFFIXES:
                continue
            data = path.read_bytes()
            digest.update(f"{path.name}\0{len(data)}\0".encode() + data)
            info = tarfile.TarInfo(f"{name}/{path.name}")
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    return f"{digest.hexdigest()[:12]}/{name}", buffer.getvalue()


def upload(pi: Pi, folder: Path) -> str:
    """Return the folder on the Pi. An identical upload is reused and never overwritten."""
    key, data = pack(folder)
    target = f"{UPLOADS}/{key}"
    parent = target.rsplit("/", 1)[0]
    temporary = f"{parent}.part-{os.getpid()}"
    # The final name appears only after the whole upload arrived.
    pi.run(
        f"if [ -d {target} ]; then cat >/dev/null; else "
        f"mkdir -p {temporary} && tar xf - -C {temporary} && mv -T {temporary} {parent}; fi",
        data,
    )
    return target


def check_version(pi: Pi, update: bool) -> None:
    """The timing is only about this code if the Pi runs the same commit."""
    if update:
        pi.run("git pull -q --ff-only && .venv/bin/python -m pip install -q -e '.[serial,policy]'")
    there = pi.run("git rev-parse HEAD").decode().strip()
    here = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True
    ).stdout.strip()
    if there != here:
        raise PiError(
            f"The Pi has version {there[:7]} and this computer has {here[:7]}. "
            "Push your commits, then run again with --update"
        )


def unpack(data: bytes, runs: Path) -> Path:
    """Unpack one run folder. Refuse anything that would land outside it."""
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as tar:
        members = tar.getmembers()
        names = {member.name.split("/")[0] for member in members}
        if len(names) != 1 or not _NAME.fullmatch(name := names.pop()):
            raise PiError("The Pi sent something other than one run")
        for member in members:
            if not (member.isfile() or member.isdir()) or ".." in member.name.split("/"):
                raise PiError(f"Unexpected item in the report: {member.name}")
        if sum(member.size for member in members) > MAX_REPORT_BYTES:
            raise PiError("The report is larger than expected")
        folder = runs / f"pi-{name}"
        folder.mkdir(parents=True)
        for member in members:
            source = tar.extractfile(member)
            if source is None:
                continue
            target = folder.joinpath(*member.name.split("/")[1:])
            target.parent.mkdir(parents=True, exist_ok=True)
            with source, target.open("xb") as out:
                shutil.copyfileobj(source, out)
    return folder


def free_port() -> int:
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port: int = probe.getsockname()[1]
        return port


def benchmark(pi: Pi, policy: str, seconds: float, *, live: bool, browser: bool) -> str:
    """Run there and show its output here. Return the name of the run folder."""
    script = f".venv/bin/python -u -m tools.benchmark --policy {policy} --seconds {seconds:g}"
    options: list[str] = []
    if live:
        port = free_port()
        script += f" --live --port {port}"
        options = ["-o", "ExitOnForwardFailure=yes", "-L", f"127.0.0.1:{port}:127.0.0.1:{port}"]
    report = None
    with subprocess.Popen(
        pi.command(script + " 2>&1", *options),
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        errors="replace",
    ) as process:
        assert process.stdout is not None
        for line in process.stdout:
            print(line, end="", flush=True)
            if line.startswith("Live telemetry ") and browser:
                webbrowser.open(f"http://127.0.0.1:{port}/")
            if line.startswith("Report "):
                report = Path(unquote(urlsplit(line.split(maxsplit=1)[1]).path)).parent.name
    if process.returncode or report is None or not _NAME.fullmatch(report):
        raise PiError("The benchmark did not finish. Its messages are above")
    return report


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--policy", type=Path, required=True, help="Policy folder")
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--host", default="microban", help="SSH name of the Pi")
    parser.add_argument(
        "--update", action="store_true", help="Pull the latest code on the Pi first"
    )
    parser.add_argument("--no-live", action="store_true", help="Do not serve the live page")
    parser.add_argument("--no-browser", action="store_true", help="Do not open any page")
    args = parser.parse_args(argv)
    if not 0 < args.seconds <= 600:
        parser.error("Use --seconds up to 600")
    try:
        check_policy(args.policy)
        pi = Pi(args.host)
        check_version(pi, args.update)
        remote = upload(pi, args.policy)
        print(f"{args.policy.resolve().name} is on {pi.host}. The run starts now.", flush=True)
        name = benchmark(
            pi, remote, args.seconds, live=not args.no_live, browser=not args.no_browser
        )
        folder = unpack(pi.run(f"tar czf - -C runs {name}"), ROOT / "runs")
    except (ImportError, ValueError, OSError, PiError) as exc:
        print(exc)
        return 1
    except KeyboardInterrupt:
        print("\nStopped here. The Pi finishes its run by itself")
        return 1
    report = folder / "report.html"
    print("Copied to this computer", report.as_uri())
    if args.no_live and not args.no_browser:
        webbrowser.open(report.as_uri())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
