"""Bulk broadcast correctness: same idea as test_broadcast.py, but at
4096/65536 bytes instead of a single small packet, to confirm the
broadcast holds at volume and not just for a tiny packet (mirrors
test_loopback_bulk.py's role relative to test_loopback_small.py in the
point-to-point suite).

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_broadcast_bulk.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_SIZES = (4096, 65536)


class TestBroadcastBulk(RingTestCase):

    def test_bulk_broadcast(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for size in _SIZES:
            pattern = bytes(i & 0xFF for i in range(size))
            for sender_index, sender in ports:
                self.clear_all()

                receivers = [(i, p) for i, p in ports if i != sender_index]
                results = broadcast_round(sender, receivers, pattern, timeout=5.0,
                                           case=self)

                for receiver_index, received in results.items():
                    with self.subTest(size=size, sender=sender_index,
                                       receiver=receiver_index):
                        self.assertEqual(received, pattern,
                                          f"port {receiver_index} only saw "
                                          f"{len(received)}/{size} bytes from "
                                          f"port {sender_index}")


if __name__ == "__main__":
    unittest.main()
