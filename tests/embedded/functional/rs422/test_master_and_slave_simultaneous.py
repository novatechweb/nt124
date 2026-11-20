"""The master and one slave transmitting at the same time on the RS422 bus.

The master's TX pair and the slaves' shared TX pair are separate wires, so
this is NOT a collision (unlike two slaves at once): both transmissions must
arrive intact. While the master sends pattern M and slave S sends pattern P:

- the master must receive exactly P;
- every slave -- including S, whose RX is on the master's pair -- must
  receive exactly M;
- nothing extra may arrive anywhere.

Every slave takes a turn as the transmitting one, at a fast baud and at
slow bauds with long frames, so a port whose TX and RX interfere with each
other (shared DMA/dir state) shows up by number.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_master_and_slave_simultaneous.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (RS422BusTestCase, describe_mismatch,  # noqa: E402
                     write_chunked)

_SETTLE = 0.3


class _Config(NamedTuple):
    baud: int
    databits: int
    parity: str
    stopbits: float
    size: int


_CONFIGS = (
    _Config(115200, 8, "n", 1.0, 1024),
    _Config(9600, 8, "n", 1.0, 512),
    _Config(1200, 8, "e", 2.0, 64),
)


def _master_pattern(size: int) -> bytes:
    return bytes(i % 251 for i in range(size))


def _slave_pattern(index: int, size: int) -> bytes:
    # Differs from the master's at every position, and per slave.
    return bytes((0xFF - (i * 3 + index)) % 256 for i in range(size))


class TestMasterAndSlaveSimultaneous(RS422BusTestCase):

    def _round(self, slave: int, config: _Config, label: str) -> None:
        master = self.master_index
        pattern_m = _master_pattern(config.size)
        pattern_s = _slave_pattern(slave, config.size)
        frame_bits = 1 + config.databits + (1 if config.parity != "n" else 0) \
            + (2 if config.stopbits > 1 else 1)
        timeout = config.size * frame_bits / config.baud + 3.0
        write_errors: list[Exception] = []
        heard: dict[int, bytes] = {}

        def reader(index: int, nbytes: int) -> None:
            heard[index] = self.take(index, nbytes, timeout=timeout)

        def writer(index: int, data: bytes) -> None:
            try:
                write_chunked(self.ports[index], data)
            except Exception as e:  # surfaced below
                write_errors.append(e)

        self.clear_all()
        readers = [threading.Thread(target=reader, args=(i, config.size),
                                    daemon=True)
                   for i in range(len(self.ports))]
        writers = [threading.Thread(target=writer, args=(master, pattern_m),
                                    daemon=True),
                   threading.Thread(target=writer, args=(slave, pattern_s),
                                    daemon=True)]
        for t in readers + writers:
            t.start()
        for t in readers + writers:
            t.join(timeout=timeout * 2)
        if write_errors:
            raise write_errors[0]

        time.sleep(_SETTLE)
        for i in range(len(self.ports)):
            heard[i] = heard.get(i, b"") + self.take(i, 1 << 16, timeout=0.0)

        problems = []
        if heard[master] != pattern_s:
            problems.append(f"master (port {master}) should hear slave "
                            f"{slave}'s data -- "
                            f"{describe_mismatch(pattern_s, heard[master])}")
        for i in self.slave_indices:
            if heard[i] != pattern_m:
                problems.append(f"slave port {i} should hear the master's "
                                f"data -- "
                                f"{describe_mismatch(pattern_m, heard[i])}")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_master_and_one_slave_transmit_together(self) -> None:
        try:
            for config in _CONFIGS:
                for _, port in self.each_port():
                    port.configure(config.baud, databits=config.databits,
                                   parity=config.parity,
                                   stopbits=config.stopbits)
                time.sleep(_SETTLE)
                for slave in self.slave_indices:
                    with self.subTest(baud=config.baud,
                                      parity=config.parity,
                                      stopbits=config.stopbits, slave=slave):
                        self._round(
                            slave, config,
                            f"@ {config.baud} {config.databits}"
                            f"{config.parity.upper()}{config.stopbits}, "
                            f"master + slave port {slave} sending "
                            f"{config.size} bytes each")
        finally:
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
