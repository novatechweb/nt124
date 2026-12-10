"""Boundary/odd-size broadcasts -- not just round powers of two (see
test_broadcast.py / test_broadcast_bulk.py for those) -- to shake out
off-by-one buffer handling (mirrors
functional/common/test_boundary_sizes.py for point-to-point pairs).

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_boundary_sizes.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_SIZES = (1, 2, 31, 32, 33, 63, 64, 65, 4095, 4096, 4097)


class TestBoundarySizes(RingTestCase):

    def test_boundary_sizes_broadcast(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for size in _SIZES:
            pattern = bytes(i & 0xFF for i in range(size))
            for sender_index, sender in ports:
                self.clear_all()

                receivers = [(i, p) for i, p in ports if i != sender_index]
                results = broadcast_round(sender, receivers, pattern, timeout=3.0,
                                           case=self)

                for receiver_index, received in results.items():
                    with self.subTest(size=size, sender=sender_index,
                                       receiver=receiver_index):
                        self.assertEqual(received, pattern,
                                          f"size={size}: port {receiver_index} "
                                          f"only saw {len(received)}/{size} "
                                          f"bytes from port {sender_index}")


if __name__ == "__main__":
    unittest.main()
