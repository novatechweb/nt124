"""Small, single-call full round trip: one port writes, its paired port
echoes back, the first port reads -- the same mechanism as
test_loopback_bulk.py, but with a payload small enough to stay on the
simple happy path. This is the baseline round-trip check for this fixture.

Requires wiring/pairs.toml to describe which /dev/ttyNT* pairs are wired
together -- see wiring/pairs.example.toml.

Run directly:
    python3 test_loopback_small.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402


class TestLoopbackSmall(PairTestCase):

    def test_small_round_trip(self) -> None:
        pattern = bytes(range(16))
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                received, echoed = loopback_round_trip(near, far, pattern, timeout=2.0)

                self.assertEqual(echoed, pattern,
                                  f"pair {index}: far side only saw {echoed!r}")
                self.assertEqual(received, pattern,
                                  f"pair {index}: near side got back {received!r}")


if __name__ == "__main__":
    unittest.main()
