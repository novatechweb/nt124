"""Fiber multi-drop ring (ECHO) topology correctness: for every possible
sender, confirms exactly the right set of ports receives the message --
not "every other port" the way RS485's shared bus works.

This is also the empirical check for whether wiring/ring.toml's port
order actually matches the physical cabling direction: if it's backwards,
the receiver sets below will come out wrong (e.g. a middle sender like
index 3 reaching ports 0-2 instead of 4-7), and this test will fail in an
easy-to-read way rather than silently giving wrong results. Run this
first on any freshly-wired or freshly-configured fixture, before trusting
any other fiber test.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list physically configured (via I2C port
expander) in point-to-point mode as the master -- see
FiberRingTestCase's docstring in support.py for the full topology rule.

Run directly:
    python3 test_ring_topology.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_PATTERN_SIZE = 16


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _PATTERN_SIZE


class TestRingTopology(FiberRingTestCase):

    def test_each_sender_reaches_exactly_the_expected_receivers(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, _ in ports:
            with self.subTest(sender=sender_index):
                pattern = _pattern_for(sender_index)
                expected = set(self.expected_receivers(sender_index))

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index, _ in ports:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(sender=sender_index, receiver=receiver_index):
                        if receiver_index in expected:
                            received = self.take(receiver_index, len(pattern),
                                                  timeout=3.0)
                            self.assertEqual(
                                received, pattern,
                                f"port {receiver_index} should be downstream "
                                f"of sender {sender_index} (up to the master) "
                                f"but didn't receive correctly "
                                f"(got {received!r})")
                        else:
                            received = self.take(receiver_index, 1, timeout=0.5)
                            self.assertEqual(
                                received, b"",
                                f"port {receiver_index} is upstream of sender "
                                f"{sender_index} and should see nothing, but "
                                f"got {received!r} -- check whether "
                                f"wiring/ring.toml's port order matches the "
                                f"physical cabling direction")

    def test_master_sees_its_own_full_loop_back(self) -> None:
        """The master is the only port whose own transmission returns to
        itself -- its signal is the only one that completes the full
        physical loop back around to its own origin."""
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        master_index = self.master_index
        pattern = _pattern_for(master_index)

        self.clear_all()
        self.speak(master_index, pattern)

        received = self.take(master_index, len(pattern), timeout=3.0)
        self.assertEqual(
            received, pattern,
            f"master port {master_index} didn't see its own transmission "
            f"loop all the way back around (got {received!r})")


if __name__ == "__main__":
    unittest.main()
