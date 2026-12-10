"""Fiber multi-drop ring (ECHO) pseudorandom-data stress: everything else
in this suite uses deterministic ramps or fixed patterns -- some DMA/buffer
bugs only surface on specific bit patterns. Mirrors
functional/rs485/test_random_stress.py, adapted for the ring's asymmetric
topology: receivers come from fiber_expected_receivers() instead of
"every other port on the bus". Seeded per sender so a failure is
reproducible.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master --
see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_random_stress.py
"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZE = 65536


class TestRingRandomStress(FiberRingTestCase):

    def test_random_payload_reaches_expected_receivers(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, _ in ports:
            with self.subTest(sender=sender_index):
                pattern = random.Random(sender_index).randbytes(_SIZE)
                expected_receivers = self.expected_receivers(sender_index)

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index in expected_receivers:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(sender=sender_index, receiver=receiver_index):
                        received = self.take(receiver_index, len(pattern),
                                              timeout=10.0)
                        self.assertEqual(
                            len(received), len(pattern),
                            f"port {receiver_index} only saw "
                            f"{len(received)}/{len(pattern)} random bytes "
                            f"from sender {sender_index}")
                        self.assertEqual(
                            received, pattern,
                            f"port {receiver_index} saw corrupted random "
                            f"data from sender {sender_index}")


if __name__ == "__main__":
    unittest.main()
