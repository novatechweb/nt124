"""Small, single-call full round trip on an RS485 2-wire point-to-point
link: one port writes, its paired port echoes back, the first port reads --
the same mechanism as test_pair_loopback_bulk.py, but with a payload small
enough to stay on the simple happy path. Mirrors
functional/common/test_loopback_small.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring).

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_loopback_small.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402


class TestPairLoopbackSmall(RS485PairTestCase):

    def test_small_round_trip(self) -> None:
        pattern = bytes(range(16))
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                received, echoed = half_duplex_round_trip(near, far, pattern, timeout=2.0)

                self.assertEqual(echoed, pattern,
                                  f"pair {index}: far side only saw {echoed!r}")
                self.assertEqual(received, pattern,
                                  f"pair {index}: near side got back {received!r}")


if __name__ == "__main__":
    unittest.main()
