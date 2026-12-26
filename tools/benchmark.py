"""Measure whether this computer keeps up the control rate, using virtual servos.

    python -m tools.benchmark --policy policies/dummy_v1 --seconds 30

Runs in real time and saves the usual report plus benchmark.json. It never opens a
port. The time a real servo cable needs is not included.
"""

from __future__ import annotations

import argparse
import json
import platform
import time
from contextlib import ExitStack, redirect_stdout
from dataclasses import asdict
from io import StringIO
from pathlib import Path

from microban_control import LiveDashboard

from CoreService import Benchmark, BenchmarkResult, RobotRuntime, Spread
from Workspace.Init.biped import build_biped

ROOT = Path(__file__).resolve().parents[1]
POLICY_STEPS = 2000


def _text(path: str) -> str | None:
    try:
        return Path(path).read_text(encoding="utf-8").strip("\0\n ")
    except (OSError, UnicodeDecodeError):
        return None


def temperature_c() -> float | None:
    value = _text("/sys/class/thermal/thermal_zone0/temp")
    return int(value) / 1000 if value else None


def computer() -> dict[str, str | None]:
    return {
        "model": _text("/proc/device-tree/model") or platform.processor() or platform.machine(),
        "system": f"{platform.system()} {platform.release()}",
        "python": platform.python_version(),
        "cpu_governor": _text("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
        # Raspberry Pi only. Anything but 0 means low voltage or heat slowed it down.
        "throttled": _text("/sys/devices/platform/soc/soc:firmware/get_throttled")
        or _text("/sys/devices/platform/soc@107c000000/soc@107c000000:firmware/get_throttled"),
    }


def time_policy(folder: Path) -> Spread:
    """The network alone, in ms per step."""
    from microban_policy import Policy, PolicyInput

    policy = Policy.load(folder)
    still = dict.fromkeys(policy.spec.joints, 0.0)
    now = PolicyInput(still, still, (0, 0, 0, 1), (0, 0, 0))
    spent = []
    for _ in range(POLICY_STEPS):
        start = time.perf_counter()
        policy.step(now)
        spent.append(1000 * (time.perf_counter() - start))
    return Spread.of(spent)


def show(result: BenchmarkResult, policy: Spread | None) -> None:
    def row(name: str, spread: Spread) -> None:
        print(f"{name:<22}{spread.typical:>9.2f}{spread.p99:>9.2f}{spread.worst:>9.2f}")

    print(f"\n{'ms':<22}{'typical':>9}{'99%':>9}{'worst':>9}")
    if policy is not None:
        row("policy alone", policy)
    for name, spread in result.parts_ms.items():
        row(name, spread)
    row("whole tick", result.work_ms)
    row("started late by", result.late_ms)
    print(
        f"\n{result.actual_hz:.2f} Hz of {result.wanted_hz} Hz. "
        f"{result.missed} of {result.ticks} ticks missed the {result.budget_ms:g} ms deadline. "
        f"Longest gap between ticks {result.longest_gap_ms:.1f} ms."
    )
    print("Virtual servos. Real cable time is not included.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--policy", type=Path, help="Policy folder. Leave out for the sine demo")
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--live", action="store_true", help="Also serve the live page")
    parser.add_argument("--port", type=int, default=0, help="Port of the live page. 0 picks one")
    args = parser.parse_args()
    runtime = RobotRuntime(frequency=100)
    alone = None
    if args.policy is not None:
        from microban_policy import Policy

        try:
            alone = time_policy(args.policy)
            runtime.mount_policy(Policy.load(args.policy))
        except (ImportError, ValueError, OSError) as exc:
            parser.error(str(exc))
    runtime.load_init(build_biped)
    runtime.load_systems("Workspace.Systems")
    benchmark = Benchmark(runtime.frequency)
    runtime.timed.connect(benchmark.add)
    before = temperature_c()
    print(f"Running for {args.seconds:g} s in real time...", flush=True)
    with ExitStack() as stack:
        live = stack.enter_context(LiveDashboard(args.port)) if args.live else None
        if live is not None:
            print("Live telemetry", live.url, flush=True)
            live.wait_for_viewer(timeout=10)
        with redirect_stdout(StringIO()):
            folder = runtime.start(
                args.seconds, root=ROOT / "runs", label="Timing benchmark", live=live, paced=True
            )
    result = benchmark.result()
    with (folder / "benchmark.json").open("x", encoding="utf-8") as out:
        json.dump(
            {
                "computer": computer(),
                "policy": None if runtime.policy is None else runtime.policy.spec.name,
                "policy_alone_ms": None if alone is None else asdict(alone),
                "temperature_c": {"before": before, "after": temperature_c()},
                "kept_up": result.kept_up,
                **asdict(result),
            },
            out,
            indent=2,
        )
    show(result, alone)
    if before is not None:
        print(f"Temperature {before:.0f} -> {temperature_c():.0f} C")
    print("Report", (folder / "report.html").as_uri())


if __name__ == "__main__":
    main()
