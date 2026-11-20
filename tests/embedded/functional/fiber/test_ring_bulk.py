"""Fiber multi-drop ring (ECHO) bulk correctness: same topology check as
test_ring_topology.py, but with a large payload (4096 bytes instead of
16), specifically to confirm a transmission never gets cut off early.

This re-verifies, under the now-corrected master-port topology, the exact
concern that drove a lengthy earlier investigation (chasing an
intermittent truncation that turned out to be a consequence of the
fixture missing its required point-to-point master port, not a real
firmware/kernel-driver/test-framework defect -- see project memory
project_fiber_ring_requires_point_to_point_master_port.md). If a
transmission were still getting cut short partway through here, the byte
count and content would both mismatch against the full expected pattern,
not just arrive late.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master --
see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_bulk.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZE = 4096


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestRingBulk(FiberRingTestCase):

    def test_bulk_transmission_never_truncated(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, _ in ports:
            with self.subTest(sender=sender_index):
                pattern = _pattern_for(sender_index)
                expected_receivers = self.expected_receivers(sender_index)

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index in expected_receivers:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(sender=sender_index, receiver=receiver_index):
                        received = self.take(receiver_index, len(pattern),
                                              timeout=5.0)
                        self.assertEqual(
                            len(received), len(pattern),
                            f"port {receiver_index} only saw "
                            f"{len(received)}/{len(pattern)} bytes from "
                            f"sender {sender_index} -- transmission was cut "
                            f"off early")
                        self.assertEqual(
                            received, pattern,
                            f"port {receiver_index} saw the full byte count "
                            f"but corrupted content from sender "
                            f"{sender_index} (got {received!r})")

    def test_master_bulk_self_loop_back_never_truncated(self) -> None:
        """The master's own full self-loop-back (see
        test_ring_topology.py's test_master_sees_its_own_full_loop_back)
        is the longest possible path a signal travels in this topology --
        the whole chain plus back to its origin -- so it's the most
        exposed case for an early cutoff."""
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        master_index = self.master_index
        pattern = _pattern_for(master_index)

        self.clear_all()
        self.speak(master_index, pattern)

        received = self.take(master_index, len(pattern), timeout=5.0)
        self.assertEqual(
            len(received), len(pattern),
            f"master port {master_index} only saw "
            f"{len(received)}/{len(pattern)} bytes of its own "
            f"self-loop-back -- transmission was cut off early")
        self.assertEqual(
            received, pattern,
            f"master port {master_index} saw the full byte count but "
            f"corrupted content in its own self-loop-back "
            f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
