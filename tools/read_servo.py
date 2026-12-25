"""Read real servos without moving them. There is no option here to move one.

python tools/read_servo.py --port /dev/ttyACM0 --scan
python tools/read_servo.py --port /dev/ttyACM0 --id 1 --seconds 10
"""

import argparse
from collections.abc import Sequence

from microban_control import (
    COMMON_IDS,
    PRACTICE,
    ActuatorLimitProfile,
    ActuatorProfile,
    BusError,
    EncoderProfile,
    Hardware,
    ServoConfig,
    ServoLink,
    ServoPort,
    connect,
)

# A loose servo can rest at any angle, so allow the whole turn.
_WHOLE_TURN = ActuatorProfile(
    "whole turn",
    None,
    ActuatorLimitProfile("whole turn", -180, EncoderProfile().angle(4095)),
    monitor=PRACTICE.monitor,
    model=PRACTICE.model,
)
_CHECKS = """Check these with the servo power off:
  - the adapter's yellow jumper is on B
  - the servo plug is fully in, and only one servo is connected
  - the 12 V supply reaches the adapter when you turn it on"""


def _ports() -> str:
    from serial.tools import list_ports

    found = [f"  {p.device}  {p.description}" for p in list_ports.comports()]
    return "Serial ports on this computer:\n" + ("\n".join(found) or "  none")


def _scan(device: str, baudrate: int, ids: Sequence[int]) -> int:
    with ServoPort(device, baudrate=baudrate) as port:
        found = port.scan(ids)
    if not found:
        print(f"No servo answered. Tried IDs {', '.join(map(str, ids))}\n{_CHECKS}")
        return 1
    print("Servos that answered:", ", ".join(map(str, found)))
    return 0


def _watch(link: ServoLink, servo_id: int, seconds: float, hz: float) -> int:
    config = ServoConfig(servo_id, name=f"servo-{servo_id}", profile=_WHOLE_TURN)
    count = max(1, round(seconds * hz))
    good = 0
    with connect([config], Hardware(link)) as rig:
        servo = rig[f"servo-{servo_id}"]
        print("Angles are measured from the encoder's middle, tick 2048")
        for index in range(count):
            if index:
                rig.wait(1 / hz)
            try:
                s = servo.poll()
            except BusError as exc:
                print(f"{rig.now():6.2f} s  no reading: {exc}")
                if isinstance(exc.__cause__, OSError):
                    break
                continue
            good += 1
            faults = ", ".join(f.code.value for f in servo.faults) or "ok"
            print(
                f"{s.time_s:6.2f} s  tick {s.position_ticks:4d}  {s.position_deg:7.2f} deg  "
                f"{s.voltage_v:4.1f} V  {s.current_a:5.3f} A  {s.temperature_c:3.0f} C  {faults}"
            )
    print(f"{good} of {count} readings succeeded")
    if not good:
        print(_CHECKS)
    return 0 if good == count else 1


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--port", required=True, help="Such as /dev/ttyACM0 or COM3")
    parser.add_argument("--baud", type=int, default=1_000_000)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--scan", action="store_true", help="List the servos that answer")
    action.add_argument("--id", type=int, help="Read one servo")
    parser.add_argument("--all", action="store_true", help="Scan every ID from 0 to 253")
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--hz", type=float, default=5.0, help="Readings per second, up to 50")
    args = parser.parse_args(argv)
    if not 0 < args.hz <= 50 or not 0 < args.seconds <= 3600:
        parser.error("Use --hz up to 50 and --seconds up to 3600")
    try:
        if args.scan:
            return _scan(args.port, args.baud, range(254) if args.all else COMMON_IDS)
        return _watch(ServoLink(args.port, args.baud), args.id, args.seconds, args.hz)
    except (ImportError, ValueError) as exc:
        parser.error(str(exc))
    except BusError as exc:
        print(exc)
    except OSError as exc:
        print(f"Could not use {args.port}: {exc}\n{_ports()}")
        print("On the Pi, your user must be in the dialout group. Check with: groups")
    except KeyboardInterrupt:
        print("\nStopped")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
