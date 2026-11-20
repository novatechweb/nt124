"""Boundary/odd-size transmissions on the fiber multi-drop ring (ECHO) --
not just round powers of two (see test_ring_bulk.py for those) -- to shake
out off-by-one buffer handling. Mirrors
functional/rs485/test_boundary_sizes.py, adapted for the ring's asymmetric
topology: receivers come from fiber_expected_receivers() instead of
"every other port on the bus".

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master --
see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_boundary_sizes.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZES = (1, 2, 31, 32, 33, 63, 64, 65, 4095, 4096, 4097)


class TestRingBoundarySizes(FiberRingTestCase):

    def test_boundary_sizes(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for size in _SIZES:
            pattern = bytes(i & 0xFF for i in range(size))
            for sender_index, _ in ports:
                expected_receivers = self.expected_receivers(sender_index)

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index in expected_receivers:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(size=size, sender=sender_index,
                                       receiver=receiver_index):
                        received = self.take(receiver_index, len(pattern),
                                              timeout=3.0)
                        self.assertEqual(received, pattern,
                                          f"size={size}: port {receiver_index} "
                                          f"only saw {len(received)}/{size} "
                                          f"bytes from port {sender_index}")


if __name__ == "__main__":
    unittest.main()
