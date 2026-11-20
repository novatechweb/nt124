"""Pseudorandom-data stress: everything else in this suite uses
deterministic ramps or fixed patterns -- some DMA/buffer bugs only
surface on specific bit patterns (mirrors
functional/common/test_random_stress.py for point-to-point pairs). Seeded
per sender so a failure is reproducible.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_random_stress.py
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_SIZE = 65536


class TestRandomStress(RingTestCase):

    def test_random_payload_broadcast(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, sender in ports:
            with self.subTest(sender=sender_index):
                self.clear_all()

                pattern = random.Random(sender_index).randbytes(_SIZE)
                receivers = [(i, p) for i, p in ports if i != sender_index]
                results = broadcast_round(sender, receivers, pattern, timeout=5.0,
                                           case=self)

                for receiver_index, received in results.items():
                    self.assertEqual(len(received), _SIZE,
                                      f"port {receiver_index} only saw "
                                      f"{len(received)}/{_SIZE} bytes from "
                                      f"port {sender_index}")
                    self.assertEqual(received, pattern,
                                      f"port {receiver_index} saw corrupted "
                                      f"data from port {sender_index}")


if __name__ == "__main__":
    unittest.main()
