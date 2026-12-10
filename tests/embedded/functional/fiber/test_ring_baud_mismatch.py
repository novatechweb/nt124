"""Line-coding mismatch sanity check on the fiber multi-drop ring
(ECHO): one receiver is deliberately configured at a different baud
than the sender and the rest of the chain, confirming the expected,
boring outcome -- that receiver gets garbled data, not a hang and not
(worse) a false clean match -- and that the mismatch is purely local to
that one receiver's own UART decode, with no effect on any other
downstream listener.

This follows from relay being a passive hop-to-hop passthrough rather
than a per-hop UART decode/re-encode (the sub-microsecond propagation
delays measured directly in a logic-analyzer capture support this --
see project memory project_fiber_rts_does_not_gate_tx.md for that
capture, even though it was taken to investigate something else): a
receiver's own baud setting only affects how ITS OWN UART decodes the
incoming signal, not what gets relayed onward to anyone further
downstream.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master,
and at least 3 ports total -- see FiberRingTestCase's docstring in
support.py.

Run directly:
    python3 test_ring_baud_mismatch.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZE = 4096
_SENDER_BAUD = 115200
_MISMATCHED_BAUD = 9600


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestRingBaudMismatch(FiberRingTestCase):

    def test_mismatched_receiver_gets_garbage_others_unaffected(self) -> None:
        ports = list(self.each_port())
        if len(ports) < 3:
            self.skipTest("needs at least 3 ports on the ring")

        sender_index, _ = ports[0]
        mismatched_index, _ = ports[1]

        for idx, p in ports:
            p.configure(_MISMATCHED_BAUD if idx == mismatched_index
                        else _SENDER_BAUD)

        pattern = _pattern_for(sender_index)
        expected = self.expected_receivers(sender_index)

        self.clear_all()
        self.speak(sender_index, pattern)

        # The mismatched receiver: not a hang (take() always returns
        # within its timeout regardless), and not a false clean match.
        mismatched_received = self.take(mismatched_index, len(pattern),
                                         timeout=3.0)
        self.assertNotEqual(
            mismatched_received, pattern,
            f"port {mismatched_index}, configured at {_MISMATCHED_BAUD} "
            f"against the sender's {_SENDER_BAUD}, decoded the pattern "
            f"correctly anyway -- either baud mismatch doesn't corrupt "
            f"data the way expected, or this run got unlucky")

        # Everyone else downstream: the mismatch must be purely local to
        # the mismatched receiver's own decode, not a chain-wide problem.
        for receiver_index in expected:
            if receiver_index in (sender_index, mismatched_index):
                continue
            with self.subTest(receiver=receiver_index):
                received = self.take(receiver_index, len(pattern), timeout=3.0)
                self.assertEqual(
                    received, pattern,
                    f"port {receiver_index} didn't cleanly receive sender "
                    f"{sender_index}'s pattern even though only port "
                    f"{mismatched_index} was misconfigured -- the baud "
                    f"mismatch leaked beyond its own receiver "
                    f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
