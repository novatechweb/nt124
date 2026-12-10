"""Pseudorandom-data stress on an RS485 2-wire point-to-point link:
everything else in this suite uses deterministic ramps or fixed fill bytes
-- some DMA/buffer bugs only surface on specific bit patterns (long runs of
0xFF, alternating bits) that a simple ramp never produces. Seeded per pair
so a failure is reproducible.

Mirrors functional/common/test_random_stress.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring).

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_random_stress.py
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402

_SIZE = 65536


class TestPairRandomStress(RS485PairTestCase):

    def test_random_payload_round_trip(self) -> None:
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                pattern = random.Random(index).randbytes(_SIZE)
                received, echoed = half_duplex_round_trip(
                    near, far, pattern, timeout=5.0)

                self.assertEqual(len(echoed), _SIZE,
                                  f"pair {index}: far side only saw "
                                  f"{len(echoed)}/{_SIZE} bytes")
                self.assertEqual(echoed, pattern,
                                  f"pair {index}: far side received corrupted data")

                self.assertEqual(len(received), _SIZE,
                                  f"pair {index}: dropped data, got "
                                  f"{len(received)}/{_SIZE} bytes back")
                self.assertEqual(received, pattern, f"pair {index}: corruption")


if __name__ == "__main__":
    unittest.main()
