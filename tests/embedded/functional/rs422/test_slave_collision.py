"""Deliberate bus-arbitration violation on the RS422 bus: two slaves transmit
at the same time with no sequencing between them at all, so both drive the
joined slave TX pairs at once. Unlike test_slave_turnaround.py (immediate
back-to-back turns, but only one slave active at a time).

The firmware doesn't arbitrate or detect simultaneous transmitters (see
RS422BusTestCase's docstring in support.py), so the master hears garbled
data. This test exists to document that failure mode explicitly rather than
leave it implicit. The real requirement is that a collision degrades to
corrupted/lost data, never a hang or a stuck state: that's what
test_bus_recovers_after_collision checks.
test_collision_corrupts_data separately documents the corruption itself as a
known, expected limitation.

(The master and one slave transmitting together is NOT a collision -- see
test_master_and_slave_simultaneous.py.)

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_slave_collision.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, simultaneous_round  # noqa: E402

_SIZE = 4096


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestSlaveCollision(RS422BusTestCase):

    def _collide(self, a_index: int, b_index: int) -> bytes:
        """Slaves a and b transmit together; returns what the master heard."""
        master = self.master_index
        self.clear_all()
        results = simultaneous_round(
            self.ports[a_index], _pattern_for(a_index),
            self.ports[b_index], _pattern_for(b_index),
            [(master, self.ports[master])], timeout=2.0, case=self)
        return results[master]

    def test_bus_recovers_after_collision(self) -> None:
        """The real requirement: a deliberate collision must not hang or
        permanently wedge the bus. Afterward every sender -- the master, the
        two colliders and an uninvolved slave -- must get through cleanly."""
        for _, port in self.each_port():
            port.configure(115200)

        a_index, b_index, other_index = self.slave_indices[:3]
        self._collide(a_index, b_index)

        proof = bytes(range(251)) * 4
        for sender in (self.master_index, a_index, b_index, other_index):
            role = "master" if sender == self.master_index else "slave"
            with self.subTest(sender=sender):
                self.check_bus_round(
                    sender, proof,
                    f"{role} port {sender} sending after slaves {a_index} "
                    f"and {b_index} collided -- the bus may not have "
                    f"recovered")

    @unittest.expectedFailure
    def test_collision_corrupts_data(self) -> None:
        """Documents the known limitation itself: with no arbitration, two
        slaves transmitting at once should NOT produce a clean
        concatenation of both patterns at the master. Expected to fail -- an
        unexpected pass here would mean the hardware/firmware has started
        handling collisions somehow, which would be worth investigating on
        its own."""
        for _, port in self.each_port():
            port.configure(115200)

        a_index, b_index = self.slave_indices[:2]
        expected = _pattern_for(a_index) + _pattern_for(b_index)
        received = self._collide(a_index, b_index)

        self.assertEqual(
            received, expected,
            f"the master unexpectedly saw a clean concatenation of slaves "
            f"{a_index}'s and {b_index}'s data despite no bus arbitration")


if __name__ == "__main__":
    unittest.main()
