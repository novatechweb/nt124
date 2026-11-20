"""Pseudorandom-data stress: everything else in this suite uses
deterministic ramps or fixed fill bytes (see test_loopback_bulk.py,
test_concurrent_pairs.py) -- some DMA/buffer bugs only surface on specific
bit patterns (long runs of 0xFF, alternating bits) that a simple ramp
never produces. Seeded per pair so a failure is reproducible.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_random_stress.py
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402

_SIZE = 65536


class TestRandomStress(PairTestCase):

    def test_random_payload_round_trip(self) -> None:
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                pattern = random.Random(index).randbytes(_SIZE)
                received, echoed = loopback_round_trip(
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
