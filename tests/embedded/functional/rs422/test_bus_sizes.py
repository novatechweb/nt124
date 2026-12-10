"""Payload sizes on the RS422 bus: odd sizes around the USB packet (32) and
DMA buffer boundaries to shake out off-by-one handling, and bulk transfers
to confirm the bus holds at volume. Mirrors rs485/test_boundary_sizes.py and
test_broadcast_bulk.py with the RS422 receiver rule: for every sender (the
master, then each slave on its own) the expected receivers must get the
data intact and every other port must hear nothing.

The pattern is a 251-byte-period ramp (not a 256-byte one), so a dropped or
repeated block of any size shows up as a shifted pattern.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_sizes.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, ramp_pattern  # noqa: E402

_BOUNDARY_SIZES = (1, 2, 31, 32, 33, 63, 64, 65, 4095, 4096, 4097)
_BULK_SIZES = (4096, 65536)


class TestBusSizes(RS422BusTestCase):

    def _all_senders(self, sizes, timeout: float) -> None:
        for _, port in self.each_port():
            port.configure(115200)
        for size in sizes:
            pattern = ramp_pattern(size)
            for sender in [self.master_index] + self.slave_indices:
                role = "master" if sender == self.master_index else "slave"
                with self.subTest(size=size, sender=sender):
                    self.check_bus_round(
                        sender, pattern,
                        f"{role} port {sender} sending {size} bytes",
                        timeout=timeout)

    def test_boundary_sizes(self) -> None:
        self._all_senders(_BOUNDARY_SIZES, timeout=5.0)

    def test_bulk(self) -> None:
        # 65536 bytes is ~5.7 s on the wire at 115200 8N1.
        self._all_senders(_BULK_SIZES, timeout=20.0)


if __name__ == "__main__":
    unittest.main()
