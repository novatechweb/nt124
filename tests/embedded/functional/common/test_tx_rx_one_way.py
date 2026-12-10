"""One-way TX/RX isolation: one port writes, the other just receives --
no echo, no round trip. Isolates the TX path on the sender from the RX
path on the receiver, catching bugs a round trip could mask if a
compensating error exists on both ends. See test_loopback_small.py /
test_loopback_bulk.py for the round-trip equivalents.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_tx_rx_one_way.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, tx_one_way  # noqa: E402


class TestTxRxOneWay(PairTestCase):

    def _check(self, label: str, sender, receiver, pattern: bytes) -> None:
        sender.configure(115200)
        receiver.configure(115200)
        received = tx_one_way(sender, receiver, pattern)
        self.assertEqual(received, pattern,
                          f"{label}: receiver got {len(received)}/"
                          f"{len(pattern)} bytes")

    def test_small_one_way(self) -> None:
        pattern = bytes(range(16))
        for index, near, far in self.each_pair():
            with self.subTest(pair=index, direction="a->b"):
                self._check(f"pair {index} a->b", near, far, pattern)
            with self.subTest(pair=index, direction="b->a"):
                self._check(f"pair {index} b->a", far, near, pattern)

    def test_bulk_one_way(self) -> None:
        pattern = bytes(i & 0xFF for i in range(4096))
        for index, near, far in self.each_pair():
            with self.subTest(pair=index, direction="a->b"):
                self._check(f"pair {index} a->b", near, far, pattern)
            with self.subTest(pair=index, direction="b->a"):
                self._check(f"pair {index} b->a", far, near, pattern)


if __name__ == "__main__":
    unittest.main()
