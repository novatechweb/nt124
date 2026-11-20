"""BREAK propagation over the fiber multi-drop ring (ECHO): one port
holds TX low (a real BREAK condition) while claiming the chain, checking
it propagates correctly to exactly its expected downstream receivers --
not a full broadcast, unlike functional/rs485/test_break.py's shared bus.

Unlike functional/rs485/test_break.py, a break does arrive here: confirmed
on hardware (2026-10-23) that every downstream receiver sees a single
0x00 where the break was, the same shape an nt124 receiving a break over
the RS232 pairs delivers (see
known_issues/received-break-not-distinguished-from-framing-error.md). The
RS485 bus shows no byte, most likely because send_break never drives the
dir pin there, so the break never reaches the bus
(known_issues/send-break-does-not-drive-dir-or-honor-duration.md). Nothing
fiber-specific has been shown to turn the break into a 0x00; only the
resulting byte pattern was observed, identical across every
sender/receiver pair in one full run. If a future run shows a different
shape (e.g. the byte count varies), don't assume this is still accurate
without re-checking.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master
-- see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_break.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase, write_chunked  # noqa: E402

_PREFIX = bytes(range(16))
_SUFFIX = bytes(range(16, 32))
_BREAK_DURATION = 0.25
# Spurious byte the receiving UART decodes where the break was -- see the
# module docstring.
_BREAK_ARTIFACT = b"\x00"
_EXPECTED = _PREFIX + _BREAK_ARTIFACT + _SUFFIX


class TestRingBreak(FiberRingTestCase):

    def test_break_reaches_exactly_the_expected_receivers(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for sender_index, sender in ports:
            with self.subTest(sender=sender_index):
                expected = self.expected_receivers(sender_index)

                self.clear_all()
                sender.set_rts(True)
                try:
                    write_chunked(sender, _PREFIX)
                    sender.drain()
                    sender.send_break(_BREAK_DURATION)
                    write_chunked(sender, _SUFFIX)
                    sender.drain()
                finally:
                    sender.set_rts(False)

                for receiver_index, _ in ports:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(sender=sender_index,
                                       receiver=receiver_index):
                        if receiver_index in expected:
                            received = self.take(receiver_index,
                                                  len(_EXPECTED), timeout=3.0)
                            self.assertEqual(
                                received, _EXPECTED,
                                f"port {receiver_index} should be downstream "
                                f"of sender {sender_index} (up to the master) "
                                f"but didn't cleanly see prefix+suffix across "
                                f"the break (got {received!r})")
                        else:
                            received = self.take(receiver_index, 1, timeout=0.5)
                            self.assertEqual(
                                received, b"",
                                f"port {receiver_index} is upstream of sender "
                                f"{sender_index} and should see nothing, but "
                                f"got {received!r}")


if __name__ == "__main__":
    unittest.main()
