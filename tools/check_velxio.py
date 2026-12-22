"""Replay Python bus traffic through the actual two chip binaries in Pi5-Practice.vlx.
This small WASM host supplies simulated power, time and UART bytes only.
Run after pip install -e ".[dev]". No browser, trial, or external device is used.
"""

from __future__ import annotations

import base64
import hashlib
import json
import struct
from collections.abc import Callable
from pathlib import Path

import wasmtime as wasm
from microban_control import STS3215, FaultCode, ServoBus, ServoConfig

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT.parent / "Velxio-STS3215" / "Pi5-Practice.vlx"
EXPECTED = "fa065fe4093832988c691cb7d4322feeded5402fd76d758763a40a7ee240b816"


class Chip:
    def __init__(self, binary: bytes, servo_id: int) -> None:
        if hashlib.sha256(binary).hexdigest() != EXPECTED:
            raise ValueError("Review the changed Velxio chip before running this fixture")
        self.store = store = wasm.Store()
        store.set_limits(memory_size=1024 * 1024)
        module = wasm.Module(store.engine, binary)
        self.mem = wasm.Memory(store, wasm.MemoryType(wasm.Limits(2, None)))
        self.time_ns = 0
        self.attrs: dict[int, float] = {}
        self.pins: dict[int, str] = {}
        self.load = 0.0
        self.load_key: int | None = None
        self.reply = bytearray()
        self.rx_index = 0

        def name(ptr: int) -> str:
            return self.mem.read(store, ptr, ptr + 24).split(b"\x00")[0].decode()

        def pin(ptr: int, mode: int) -> int:
            key = len(self.pins) + 1
            self.pins[key] = name(ptr)
            return key

        def attr(ptr: int, default: float) -> int:
            key = len(self.attrs) + 1
            self.attrs[key] = float(servo_id) if name(ptr) == "id" else default
            if name(ptr) == "load":
                self.load_key = key
            return key

        def attach(ptr: int) -> int:
            baud, self.rx_index = struct.unpack("<II", self.mem.read(store, ptr + 8, ptr + 16))
            assert baud == 1000000
            return 1

        def send(uart: int, ptr: int, n: int) -> int:
            self.reply.extend(self.mem.read(store, ptr, ptr + n))
            return 1

        def read_attr(key: int) -> float:
            return self.load if key == self.load_key else self.attrs[key]

        def read_pin(pin_id: int) -> float:
            return 12.0 if self.pins[pin_id] == "V12" else 0.0

        def success(*args: int) -> int:
            return 1

        def noop(*args: int) -> None:
            return None

        hooks: dict[str, Callable[..., object]] = {
            "vx_pin_register": pin,
            "vx_attr_register": attr,
            "vx_attr_read": read_attr,
            "vx_uart_attach": attach,
            "vx_framebuffer_init": success,
            "vx_timer_create": success,
            "vx_timer_start": noop,
            "vx_sim_now_nanos": lambda: self.time_ns,
            "vx_buffer_write": noop,
            "vx_pin_wired": success,
            "vx_pin_read_analog": read_pin,
            "vx_uart_write": send,
        }
        linker = wasm.Linker(store.engine)
        linker.define(store, "env", "memory", self.mem)
        for item in module.imports:
            if isinstance(item.type, wasm.FuncType):
                assert item.name
                linker.define_func("env", item.name, item.type, hooks[item.name])
        exports = linker.instantiate(store, module).exports(store)
        setup = exports["chip_setup"]
        table = exports["__indirect_function_table"]
        assert isinstance(setup, wasm.Func) and isinstance(table, wasm.Table)
        setup(store)
        rx = table.get(store, self.rx_index)
        assert isinstance(rx, wasm.Func)
        self.rx = rx

    def exchange(self, request: bytes) -> bytes:
        self.reply.clear()
        for b in request:
            self.rx(self.store, 0, b)
        return bytes(self.reply)


class Pair:
    def __init__(self) -> None:
        self.chips: list[Chip] = []
        project = json.loads(PROJECT.read_text(encoding="utf8"))
        for part in project["components"]:
            if part["metadataId"] == "custom-chip":
                p = part["properties"]
                self.chips.append(Chip(base64.b64decode(p["wasmBase64"]), p["attrs"]["id"]))
        assert len(self.chips) == 2

    def exchange(self, request: bytes) -> bytes:
        return b"".join(chip.exchange(request) for chip in self.chips)

    def now(self) -> float:
        return self.chips[0].time_ns / 1e9

    def advance(self) -> None:
        for chip in self.chips:
            chip.time_ns += 200_000_000


def main() -> None:
    pair = Pair()
    bus = ServoBus(pair)
    a = STS3215(bus, ServoConfig(1), clock=pair.now)
    b = STS3215(bus, ServoConfig(2), clock=pair.now)
    assert a.ping() and b.ping()
    assert a.poll().position_ticks == b.poll().position_ticks == 2048
    a.move_to_position(-22.5)
    pair.advance()
    assert (a.poll().position_ticks, b.poll().position_ticks) == (1792, 2048)
    b.move_to_position(22.5)
    pair.advance()
    assert (a.poll().position_ticks, b.poll().position_ticks) == (1792, 2304)
    assert a.poll().voltage_v == b.poll().voltage_v == 12.0
    pair.chips[0].load = 30.0
    assert a.poll().status == 32
    assert FaultCode.OVERLOAD in {f.code for f in a.faults} and not b.faults
    pair.chips[0].load = 0.0
    a.poll()
    assert not a.faults
    a.stop()
    b.stop()
    assert bus.read(1, 40, 1).data == bus.read(2, 40, 1).data == b"\0"
    print(
        "PASS | 2 original Velxio WASM chips | 12 V | 1792 / 2304 ticks | overload + recovery | torque off"
    )


if __name__ == "__main__":
    main()
