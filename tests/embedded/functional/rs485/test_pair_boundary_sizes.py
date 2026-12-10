"""Boundary/odd-size transfers on an RS485 2-wire point-to-point link --
not just round powers of two (see test_pair_loopback_small.py /
test_pair_loopback_bulk.py for those) -- to shake out off-by-one buffer
handling in the kernel driver's TX/RX path.

Mirrors functional/common/test_boundary_sizes.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring).

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_boundary_sizes.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402

_SIZES = (1, 2, 31, 32, 33, 63, 64, 65, 4095, 4096, 4097)


class TestPairBoundarySizes(RS485PairTestCase):

    def test_boundary_sizes_round_trip(self) -> None:
        for size in _SIZES:
            pattern = bytes(i & 0xFF for i in range(size))
            for index, near, far in self.each_pair():
                with self.subTest(size=size, pair=index):
                    near.configure(115200)
                    far.configure(115200)
                    received, echoed = half_duplex_round_trip(
                        near, far, pattern, timeout=3.0)
                    self.assertEqual(echoed, pattern,
                                      f"pair {index} size={size}: far side "
                                      f"only saw {len(echoed)}/{size} bytes")
                    self.assertEqual(received, pattern,
                                      f"pair {index} size={size}: near side "
                                      f"got back {len(received)}/{size} bytes")


if __name__ == "__main__":
    unittest.main()
