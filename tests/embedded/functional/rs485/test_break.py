"""BREAK propagation over the shared bus: one port holds TX low (a real
BREAK condition) while every other port on the bus is listening, checking
that it propagates correctly to every listener and nothing locks up --
not covered anywhere in this suite until now.

What this observes: no byte at all appears where the break was. That is
not the receiver dropping an errored byte -- an nt124 receiving a real
break delivers one 0x00 (measured over the RS232 point-to-point pairs, see
known_issues/received-break-not-distinguished-from-framing-error.md). The
likely reason nothing arrives here is that send_break only sets the USART's
break bit and never drives the dir pin, so the break never reaches the bus
(known_issues/send-break-does-not-drive-dir-or-honor-duration.md; captured
on a logic analyzer for RS422 4-wire only, not yet for RS485 2-wire). So
this test checks that a requested break leaves the bus uncorrupted and
nothing hangs; it does not show that a break propagates.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_break.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, write_chunked  # noqa: E402

_PREFIX = bytes(range(16))
_SUFFIX = bytes(range(16, 32))
_BREAK_DURATION = 0.25


class TestBreak(RingTestCase):

    def test_requested_break_leaves_the_bus_clean(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        # No byte arrives where the break was (the break most likely never
        # reaches the bus) -- see the module docstring.
        expected = _PREFIX + _SUFFIX

        for sender_index, sender in ports:
            with self.subTest(sender=sender_index):
                self.clear_all()

                write_chunked(sender, _PREFIX)
                sender.drain()
                sender.send_break(_BREAK_DURATION)
                write_chunked(sender, _SUFFIX)
                sender.drain()

                for receiver_index, _ in ports:
                    if receiver_index == sender_index:
                        continue
                    received = self.take(receiver_index, len(expected), timeout=3.0)
                    with self.subTest(receiver=receiver_index):
                        self.assertEqual(
                            received, expected,
                            f"port {receiver_index} didn't cleanly see "
                            f"prefix+suffix (with no byte where the break "
                            f"was, as expected) from port {sender_index} "
                            f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
