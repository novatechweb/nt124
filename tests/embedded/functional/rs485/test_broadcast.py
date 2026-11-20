"""Multi-drop bus broadcast correctness: one port writes, every other port
on the shared RS485 2-wire bus should receive exactly what was sent.
Unlike PairTestCase's point-to-point pairs, a port here has no single
fixed partner -- every other port on the bus is a receiver.

Exercised one sender at a time, cycling through all 8 ports. Two ports
must never transmit at once on this bus -- both drivers contend for the
same two wires and garble each other's data, confirmed by the user; the
firmware does nothing to arbitrate or detect that, so it's purely a
test/application-level discipline. See support.RingTestCase's docstring.

For volume, see test_broadcast_bulk.py.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_broadcast.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_PATTERN = bytes(range(16))


class TestBroadcast(RingTestCase):

    def test_one_sender_reaches_every_other_port(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, sender in ports:
            self.clear_all()

            receivers = [(i, p) for i, p in ports if i != sender_index]
            results = broadcast_round(sender, receivers, _PATTERN, case=self)

            for receiver_index, received in results.items():
                with self.subTest(sender=sender_index, receiver=receiver_index):
                    self.assertEqual(received, _PATTERN,
                                      f"port {receiver_index} didn't see port "
                                      f"{sender_index}'s broadcast correctly "
                                      f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
