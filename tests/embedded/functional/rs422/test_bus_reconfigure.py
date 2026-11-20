"""Reconfiguring the RS422 bus ports: changing the line coding must not put
anything on the wire, and a transfer sent right after must come through clean.

A real line-coding change disables and re-enables the USART
(set_uart_parameters() in uart.c), and re-enabling TX makes the hardware
send an idle frame. The firmware used to emit a spurious byte this way on
every SET_LINE_CODING; it now skips the reconfigure when nothing changed
(commit 2ae22aa), but a real change still goes through that path, so it is
checked here from the outside. Mirrors
functional/common/test_reconfigure_under_traffic.py. See also
known_issues/line-coding-change-corrupts-in-flight-dma.md, which is about a
change landing mid-transfer; neither test here reconfigures during one.

- test_reconfigure_is_silent: every port is reconfigured through a series of
  bauds and frame formats, one change after another, and after each change
  nothing may be heard anywhere. On this bus a stray byte from any port
  lands on the master's RX (slave) or every slave's RX (master).
- test_rapid_reconfigure_then_transfer: the bus is cleared, every port is
  reconfigured, and the sender transmits at once -- no settle, no drain.
  The expected receivers must get exactly the pattern, so a stray byte ahead
  of it shows up as a mismatch, and every other port must hear nothing.
  Every port takes a turn as the sender.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_reconfigure.py
"""
import sys
import time
import unittest
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, describe_mismatch  # noqa: E402

_PATTERN = bytes(range(16))
_SETTLE = 0.3
_QUIET = 0.5


class _Config(NamedTuple):
    baud: int
    databits: int
    parity: str
    stopbits: float

    def describe(self) -> str:
        return f"{self.baud} {self.databits}{self.parity.upper()}{self.stopbits}"


# Consecutive entries always differ, so every step is a real change.
_CONFIGS = (
    _Config(9600, 8, "n", 1.0),
    _Config(115200, 8, "n", 1.0),
    _Config(230400, 8, "n", 1.0),
    _Config(115200, 8, "n", 1.0),
    _Config(19200, 8, "e", 2.0),
    _Config(115200, 8, "n", 1.0),
    _Config(1200, 8, "e", 2.0),
    _Config(115200, 7, "o", 1.0),
    _Config(115200, 8, "n", 1.0),
)


def _apply(case: RS422BusTestCase, config: _Config) -> None:
    for _, port in case.each_port():
        port.configure(config.baud, databits=config.databits,
                       parity=config.parity, stopbits=config.stopbits)


class TestBusReconfigure(RS422BusTestCase):

    def test_reconfigure_is_silent(self) -> None:
        try:
            for config in _CONFIGS:
                with self.subTest(config=config.describe()):
                    self.clear_all()
                    _apply(self, config)
                    time.sleep(_QUIET)
                    problems = []
                    for i in range(len(self.ports)):
                        got = self.take(i, 1 << 16, timeout=0.0)
                        if got:
                            role = ("master" if i == self.master_index
                                    else "slave")
                            problems.append(
                                f"port {i} ({role}) heard {len(got)} bytes "
                                f"({got[:16].hex(' ')})")
                    if problems:
                        self.fail(f"after reconfiguring every port to "
                                  f"{config.describe()}: "
                                  + "; ".join(problems))
        finally:
            _apply(self, _Config(115200, 8, "n", 1.0))

    def test_rapid_reconfigure_then_transfer(self) -> None:
        try:
            for sender in [self.master_index] + self.slave_indices:
                role = "master" if sender == self.master_index else "slave"
                expected = set(self.expected_receivers(sender))
                for cycle, config in enumerate(_CONFIGS):
                    with self.subTest(sender=sender, cycle=cycle,
                                      config=config.describe()):
                        self.clear_all()
                        _apply(self, config)
                        self.speak(sender, _PATTERN)

                        heard = {i: b"" for i in range(len(self.ports))}
                        for i in expected:
                            heard[i] = self.take(i, len(_PATTERN), timeout=2.0)
                        time.sleep(_SETTLE)
                        for i in heard:
                            heard[i] += self.take(i, 1 << 16, timeout=0.0)

                        problems = []
                        for i, got in heard.items():
                            want = _PATTERN if i in expected else b""
                            if got == want:
                                continue
                            r = "master" if i == self.master_index else "slave"
                            problems.append(
                                f"port {i} ({r}): "
                                + (describe_mismatch(want, got) if want else
                                   f"expected nothing, got {len(got)} bytes "
                                   f"({got[:16].hex(' ')})"))
                        if problems:
                            self.fail(
                                f"{role} port {sender} sending right after "
                                f"every port was reconfigured to "
                                f"{config.describe()}: " + "; ".join(problems))
        finally:
            _apply(self, _Config(115200, 8, "n", 1.0))


if __name__ == "__main__":
    unittest.main()
