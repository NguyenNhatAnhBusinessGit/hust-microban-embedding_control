"""Measure how long real servo messages take on the cable. This never moves a servo.

    python -m tools.time_servos --port /dev/ttyACM0

It only reads, through a read-only port. One connected servo is enough. The time for a
move command is estimated from a read, because a read carries more bytes.
"""

import argparse
import time
from collections.abc import Callable, Sequence

from microban_control import COMMON_IDS, BusError, FaultCode, ServoBus, ServoPort

from CoreService import Spread

JOINTS = 12
STATE = (56, 15)  # The same registers as a normal reading.


def measure(
    bus: ServoBus,
    ids: Sequence[int],
    count: int,
    clock: Callable[[], float] = time.perf_counter,
) -> tuple[list[float], int]:
    """Time of each good read in ms, and how many got no answer."""
    spent, lost = [], 0
    for index in range(count):
        start = clock()
        try:
            bus.read(ids[index % len(ids)], *STATE)
        except BusError as exc:
            if exc.code != FaultCode.TIMEOUT:
                raise
            lost += 1
            continue
        spent.append(1000 * (clock() - start))
    return spent, lost


def show(spent: Sequence[float], lost: int, hz: int) -> None:
    one = Spread.of(spent)
    print(f"One read: typical {one.typical:.2f} ms, 99% {one.p99:.2f}, worst {one.worst:.2f}")
    print(f"No answer: {lost} of {len(spent) + lost}")
    budget = 1000 / hz
    # Averages add up over a tick. A single slow read does not repeat 12 times.
    mean = sum(spent) / len(spent)
    for name, messages in (("Read all 12", JOINTS), ("Read and move all 12", 2 * JOINTS)):
        total = messages * mean
        fits = "fits" if total < 0.7 * budget else "is tight" if total < budget else "does not fit"
        print(f"{name}: about {total:.1f} ms. It {fits} in the {budget:g} ms tick at {hz} Hz")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--port", required=True, help="Such as /dev/ttyACM0 or COM3")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--count", type=int, default=2000, help="How many reads")
    parser.add_argument("--hz", type=int, default=100, help="Control rate to compare with")
    args = parser.parse_args(argv)
    if not 1 <= args.count <= 100_000 or not 1 <= args.hz <= 1000:
        parser.error("Use --count up to 100000 and --hz up to 1000")
    try:
        with ServoPort(args.port, baudrate=args.baud) as port:
            ids = port.scan(COMMON_IDS)
            if not ids:
                print("No servo answered. Run tools/read_servo.py --scan for a checklist")
                return 1
            print("Reading servo", ", ".join(map(str, ids)))
            spent, lost = measure(ServoBus(port), ids, args.count)
    except (ImportError, ValueError) as exc:
        parser.error(str(exc))
    except (BusError, OSError) as exc:
        print(f"Could not finish on {args.port}: {exc}")
        return 1
    if not spent:
        print("The servo stopped answering")
        return 1
    show(spent, lost, args.hz)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
