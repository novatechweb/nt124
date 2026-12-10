"""Deliberate collision on an RS485 2-wire point-to-point link: near and
far both transmit at the same time with no sequencing between them at all
-- unlike every other test_pair_*.py file, which (via half_duplex_round_
trip() or tx_one_way()) always keeps exactly one side driving the wire at
once.

Mirrors functional/rs485/test_collision.py (the shared-bus/ring version),
adapted for a dedicated 2-wire pair: each pair here is its own
electrically isolated link (see RS485PairTestCase's docstring), so there's
no uninvolved third port to act as a clean observer the way the bus
version has. Instead: recovery is checked by having the *same* pair
round-trip cleanly right after the collision, and corruption is documented
by having each side read back whatever its own RX pin saw while its own TX
driver was also contending for the line -- near and far are each used as
both a writer and a receiver at once here (safe: pyserial's read() and
write() are independent OS-level calls on the same fd, no shared lock
between them), unlike the rest of this folder where a Peer is always
either the writer or the reader within a given leg, never both.

The firmware doesn't arbitrate or detect simultaneous transmitters on this
link, same as the shared bus (see project memory
project_multidrop_bus_no_collision_arbitration.md). The real requirement
is that a collision degrades to corrupted/lost data, never a hang or a
stuck state needing an application restart -- that's what
test_link_recovers_after_collision checks. test_collision_corrupts_data
separately documents the corruption itself as a known, expected
limitation.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_collision.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (  # noqa: E402
    RS485PairTestCase, half_duplex_round_trip, simultaneous_round)

_SIZE = 2048
_RECOVERY_PATTERN = bytes(range(16))


def _collide(index: int, near, far):
    """Have `near` and `far` transmit distinct, recognizable patterns at
    the same time, with no sequencing between them. Returns
    {0: near's received bytes, 1: far's received bytes} -- see module
    docstring for why each Peer is both writer and receiver here."""
    pattern_near = bytes([0x10 + index]) * _SIZE
    pattern_far = bytes([0x80 + index]) * _SIZE
    return pattern_near, pattern_far, simultaneous_round(
        near, pattern_near, far, pattern_far,
        [(0, near), (1, far)], timeout=3.0)


class TestPairCollision(RS485PairTestCase):

    def test_link_recovers_after_collision(self) -> None:
        """The real requirement: a deliberate collision must not hang or
        wedge a pair's link. Afterward, an ordinary round trip on the same
        pair must still get through cleanly."""
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                _collide(index, near, far)

                received, echoed = half_duplex_round_trip(
                    near, far, _RECOVERY_PATTERN, timeout=2.0)
                self.assertEqual(
                    echoed, _RECOVERY_PATTERN,
                    f"pair {index}: far side didn't cleanly round-trip "
                    f"right after a deliberate collision -- the link may "
                    f"not have recovered")
                self.assertEqual(
                    received, _RECOVERY_PATTERN,
                    f"pair {index}: near side didn't cleanly round-trip "
                    f"right after a deliberate collision -- the link may "
                    f"not have recovered")

    @unittest.expectedFailure
    def test_collision_corrupts_data(self) -> None:
        """Documents the known limitation itself: with no arbitration,
        both ends transmitting at once should NOT produce a clean
        exchange -- each side's RX pin sees its own TX driver contending
        with the other side's, not a usable copy of what the other side
        sent. Expected to fail -- an unexpectedly clean pass here would
        mean the hardware/firmware has started handling contention
        somehow, which would be worth investigating on its own."""
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                near.configure(115200)
                far.configure(115200)
                pattern_near, pattern_far, results = _collide(index, near, far)

                self.assertEqual(
                    results[0], pattern_far,
                    f"pair {index}: near unexpectedly saw far's pattern "
                    f"cleanly despite no collision arbitration")
                self.assertEqual(
                    results[1], pattern_near,
                    f"pair {index}: far unexpectedly saw near's pattern "
                    f"cleanly despite no collision arbitration")


if __name__ == "__main__":
    unittest.main()
