"""Stress on the RS422 bus. Mirrors rs485/test_random_stress.py and
test_round_robin_stress.py with the RS422 receiver rule (the expected
receivers get the data intact, every other port hears nothing).

- test_random_payload: 64 KiB of pseudorandom data from each sender in turn
  (the master, then every slave). Some DMA/buffer bugs only surface on
  specific bit patterns, which the ramps used elsewhere never produce.
  Seeded per sender so a failure is reproducible.
- test_round_robin_passes: many passes of every sender taking a turn, to
  catch state that only drifts after sustained turn-taking (a counter
  overflow, buffer wraparound, dir timing drift). The number of passes is
  NT124_BUS_STRESS_PASSES (default 20, ~2 minutes).

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_stress.py
"""
import os
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase  # noqa: E402

_RANDOM_SIZE = 65536
_PASSES = int(os.environ.get("NT124_BUS_STRESS_PASSES", "20"))


def _round_robin_pattern(index: int) -> bytes:
    return bytes([0x10 + index]) * 32


class TestBusStress(RS422BusTestCase):

    def _senders(self) -> list[int]:
        return [self.master_index] + self.slave_indices

    def _role(self, index: int) -> str:
        return "master" if index == self.master_index else "slave"

    def test_random_payload(self) -> None:
        for _, port in self.each_port():
            port.configure(115200)
        for sender in self._senders():
            with self.subTest(sender=sender):
                pattern = random.Random(sender).randbytes(_RANDOM_SIZE)
                self.check_bus_round(
                    sender, pattern,
                    f"{self._role(sender)} port {sender} sending "
                    f"{_RANDOM_SIZE} random bytes", timeout=20.0)

    def test_round_robin_passes(self) -> None:
        for _, port in self.each_port():
            port.configure(115200)
        for pass_num in range(_PASSES):
            for sender in self._senders():
                with self.subTest(pass_num=pass_num, sender=sender):
                    self.check_bus_round(
                        sender, _round_robin_pattern(sender),
                        f"pass {pass_num}: {self._role(sender)} port "
                        f"{sender} sending")


if __name__ == "__main__":
    unittest.main()
