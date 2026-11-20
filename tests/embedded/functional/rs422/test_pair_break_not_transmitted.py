"""A BREAK sent on an RS422 point-to-point pair never reaches the far port:
the receiver sees the prefix and suffix and nothing between them.

This pins a known firmware gap, not a design goal. send_break only sets
USART_CR1_SBK and never raises the `dir` pin that enables the transceiver's
driver, so on RS422/RS485 the break is generated inside the USART but never
reaches the wire (known_issues/send-break-does-not-drive-dir-or-honor-
duration.md). That was confirmed on a logic analyzer for an RS422 bus slave
at 115200; on this pair layout it was confirmed from the host, with nothing
arriving from any sender port in either direction, both straight after the
data and 1 s later. If the firmware is fixed so a
break does travel, this test should be changed to expect the one 0x00 byte,
the way functional/rs232/test_break_received.py does.

A failure here most likely means a port is still in RS232 mode, not a
firmware change: with no dir pin gating the driver, an RS232-mode sender's
break arrives as a 0x00. That is what made this fail on every pair once,
with one port left in RS232 mode after the fixture was switched. Check each
port's transceiver mode before suspecting anything else.

Also checked: the data either side of the break is intact and the link
works normally afterwards.

Run directly:
    python3 test_pair_break_not_transmitted.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     loopback_round_trip, ramp_pattern, send_with_break)

_PREFIX = bytes(range(16))
_SUFFIX = bytes(range(16, 32))
_EXPECTED = _PREFIX + _SUFFIX
_BAUDS = (115200, 9600)
_RECOVERY_PATTERN = ramp_pattern(256)


class TestPairBreakNotTransmitted(PairTestCase):

    def test_break_does_not_reach_the_receiver(self) -> None:
        try:
            for baud in _BAUDS:
                for index, a, b in self.each_pair():
                    for direction, sender, receiver in (("a->b", a, b),
                                                        ("b->a", b, a)):
                        with self.subTest(baud=baud, pair=index,
                                          direction=direction):
                            configure_pair(sender, receiver, baud)
                            received = send_with_break(
                                sender, receiver, _PREFIX, _SUFFIX)
                            self.assertEqual(
                                received, _EXPECTED,
                                f"pair {index} {direction} @ {baud}: "
                                f"expected just prefix and suffix, nothing "
                                f"for the break "
                                f"({describe_mismatch(_EXPECTED, received)})")

                            # The link must still work afterwards.
                            back, echoed = loopback_round_trip(
                                sender, receiver, _RECOVERY_PATTERN)
                            self.assertEqual(
                                echoed, _RECOVERY_PATTERN,
                                f"pair {index} {direction} @ {baud}: link "
                                f"didn't recover after the break "
                                f"({describe_mismatch(_RECOVERY_PATTERN, echoed)})")
        finally:
            for _, a, b in self.each_pair():
                a.configure(115200)
                b.configure(115200)


if __name__ == "__main__":
    unittest.main()
