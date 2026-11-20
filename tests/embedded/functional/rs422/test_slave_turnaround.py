"""Back-to-back slave turnaround on the RS422 bus: slave A transmits, then --
with no settle gap -- slave B transmits. All slaves' TX pairs are joined, so
A's driver (its `dir` pin) must have released the pair before B's takes it.
The master must receive A's pattern immediately followed by B's, in order,
with nothing missing, extra or corrupted, and no slave may hear anything:
a slave's RX is on the master's TX pair, which neither of them used.

Every ordered pair of different slaves is tried, so every slave is checked
both as the one releasing the pair and as the one taking it over. The
frame-length-dependent dir delay (tx_empty_delay_ms() in uart.c) is longest
at slow bauds with long frames, so that is run as well as 115200 8N1.

Mirrors functional/rs485/test_back_to_back_senders.py and test_turnaround.py,
with the RS422 receiver rule (master only).

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_slave_turnaround.py
"""
import sys
import time
import unittest
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (RS422BusTestCase, describe_mismatch,  # noqa: E402
                     two_sender_round)

_SIZE = 64
_SETTLE = 0.3


class _Config(NamedTuple):
    baud: int
    databits: int
    parity: str
    stopbits: float


_CONFIGS = (
    _Config(115200, 8, "n", 1.0),
    _Config(9600, 8, "n", 1.0),
    _Config(1200, 8, "e", 2.0),
)


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestSlaveTurnaround(RS422BusTestCase):

    def _turnaround(self, a_index: int, b_index: int, label: str) -> None:
        pattern_a = _pattern_for(a_index)
        pattern_b = _pattern_for(b_index)
        expected = pattern_a + pattern_b
        master = self.master_index

        self.clear_all()
        results = two_sender_round(
            self.ports[a_index], pattern_a, self.ports[b_index], pattern_b,
            [(master, self.ports[master])], timeout=3.0, case=self)
        time.sleep(_SETTLE)
        # Whatever else has arrived anywhere, however much.
        heard = {i: self.take(i, 1 << 16, timeout=0.0)
                 for i in range(len(self.ports))}
        heard[master] = results[master] + heard[master]

        problems = []
        if heard[master] != expected:
            problems.append(
                f"master (port {master}) should hear port {a_index}'s data "
                f"then port {b_index}'s -- "
                f"{describe_mismatch(expected, heard[master])}")
        for i in self.slave_indices:
            if heard[i]:
                problems.append(
                    f"slave port {i} heard {len(heard[i])} bytes "
                    f"({heard[i][:16].hex(' ')}), expected nothing")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_back_to_back_slaves_no_settle_delay(self) -> None:
        try:
            for config in _CONFIGS:
                for _, port in self.each_port():
                    port.configure(config.baud, databits=config.databits,
                                   parity=config.parity,
                                   stopbits=config.stopbits)
                time.sleep(_SETTLE)
                for a_index in self.slave_indices:
                    for b_index in self.slave_indices:
                        if a_index == b_index:
                            continue
                        with self.subTest(baud=config.baud,
                                          parity=config.parity,
                                          stopbits=config.stopbits,
                                          first=a_index, second=b_index):
                            self._turnaround(
                                a_index, b_index,
                                f"@ {config.baud} {config.databits}"
                                f"{config.parity.upper()}{config.stopbits}, "
                                f"port {a_index} then port {b_index}")
        finally:
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
