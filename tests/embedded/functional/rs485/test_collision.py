"""Deliberate bus-arbitration violation: two ports transmit at the same
time with no sequencing between them at all -- unlike
test_back_to_back_senders.py (which models the realistic worst case of
immediate back-to-back turns, but still only one sender active at once).

The firmware doesn't arbitrate or detect simultaneous transmitters (see
support.RingTestCase's docstring, confirmed by the user): two drivers on
the same differential pair at once garble each other's data. This test
exists to document that failure mode explicitly rather than leave it
implicit. The real requirement is that a collision degrades to
corrupted/lost data, never a hang or a stuck state that needs an
application restart -- that's what test_bus_recovers_after_collision
checks. test_collision_corrupts_data separately documents the corruption
itself as a known, expected limitation.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_collision.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round, simultaneous_round  # noqa: E402

_SIZE = 4096


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestCollision(RingTestCase):

    def test_bus_recovers_after_collision(self) -> None:
        """The real requirement: a deliberate collision must not hang or
        permanently wedge the bus. Afterward, an ordinary broadcast from
        an uninvolved port -- including to the two colliders themselves --
        must still get through cleanly."""
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        a_index, a = ports[0]
        b_index, b = ports[1]
        receivers = [(i, p) for i, p in ports if i not in (a_index, b_index)]

        self.clear_all()
        simultaneous_round(a, _pattern_for(a_index), b, _pattern_for(b_index),
                            receivers, timeout=2.0, case=self)

        self.clear_all()
        proof_index, proof_sender = ports[2]
        proof_pattern = _pattern_for(proof_index)
        proof_receivers = [(i, p) for i, p in ports if i != proof_index]
        results = broadcast_round(proof_sender, proof_receivers, proof_pattern,
                                   timeout=2.0, case=self)
        for receiver_index, received in results.items():
            with self.subTest(receiver=receiver_index):
                self.assertEqual(
                    received, proof_pattern,
                    f"port {receiver_index} didn't cleanly receive port "
                    f"{proof_index}'s broadcast after a deliberate "
                    f"collision -- the bus may not have recovered")

    @unittest.expectedFailure
    def test_collision_corrupts_data(self) -> None:
        """Documents the known limitation itself: with no arbitration, two
        ports transmitting at once should NOT produce a clean
        concatenation of both patterns at any listener. Expected to fail
        -- an unexpected pass here would mean the hardware/firmware has
        started handling collisions somehow, which would be worth
        investigating on its own."""
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        a_index, a = ports[0]
        b_index, b = ports[1]
        receivers = [(i, p) for i, p in ports if i not in (a_index, b_index)]
        pattern_a = _pattern_for(a_index)
        pattern_b = _pattern_for(b_index)
        expected = pattern_a + pattern_b

        self.clear_all()
        results = simultaneous_round(a, pattern_a, b, pattern_b, receivers,
                                      timeout=2.0, case=self)

        for receiver_index, received in results.items():
            with self.subTest(receiver=receiver_index):
                self.assertEqual(
                    received, expected,
                    f"port {receiver_index} unexpectedly saw a clean "
                    f"concatenation of both senders' data despite no bus "
                    f"arbitration")


if __name__ == "__main__":
    unittest.main()
