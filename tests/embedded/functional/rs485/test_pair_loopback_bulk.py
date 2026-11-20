"""Bulk-volume loopback on an RS485 2-wire point-to-point link: one port
writes, its paired port echoes back, the first port reads -- at 4096 and
65536 bytes, well past a single packet. Each pair is checked independently
via subTest, and in both directions (each side taking a turn as the
writer), so one direction's failure is reported on its own without hiding
or aborting the rest.

Mirrors functional/common/test_loopback_bulk.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring). For the
single-call, low-volume happy path, see test_pair_loopback_small.py.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_loopback_bulk.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402


class TestPairLoopbackBulk(RS485PairTestCase):

    def _check(self, label: str, near, far, size: int) -> None:
        near.configure(115200)
        far.configure(115200)
        pattern = bytes(i & 0xFF for i in range(size))

        received, echoed = half_duplex_round_trip(near, far, pattern, timeout=3.0)

        self.assertEqual(len(echoed), size,
                          f"{label}: far side only saw {len(echoed)}/{size} bytes -- "
                          f"data isn't reaching the far card over the wire")
        self.assertEqual(echoed, pattern, f"{label}: far side received corrupted data")

        self.assertEqual(len(received), size,
                          f"{label}: dropped data, got {len(received)}/{size} bytes back")
        self.assertEqual(received, pattern, f"{label}: corruption")

    def test_loopback_pattern_intact(self) -> None:
        for size in (4096, 65536):
            for index, near, far in self.each_pair():
                with self.subTest(size=size, pair=index, direction="a->b"):
                    self._check(f"pair {index} a->b", near, far, size)
                with self.subTest(size=size, pair=index, direction="b->a"):
                    self._check(f"pair {index} b->a", far, near, size)


if __name__ == "__main__":
    unittest.main()
