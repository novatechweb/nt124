"""A BREAK sent on an RS232 pair reaches the far port and arrives as exactly
one 0x00 byte between the data either side of it.

RS232 has no direction pin gating the driver, so the break really goes out
on the wire. The receiving USART sees a start bit, all-zero data and a low
stop bit: a framing error whose byte is 0x00, which the firmware flags and
delivers (observed on hardware). The kernel driver doesn't surface the
framing flag to userspace (see the docstring in
functional/rs485/test_break.py), so the byte itself is what's checked. That
the firmware can't tell this from an ordinary framing error is already
filed in known_issues/received-break-not-distinguished-from-framing-error.md.

Also checked: the data on both sides of the break is intact, and the link
works normally afterwards. Contrast functional/rs422/
test_pair_break_not_transmitted.py, where the break never reaches the wire.

Run directly:
    python3 test_break_received.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     loopback_round_trip, ramp_pattern, send_with_break)

_PREFIX = bytes(range(16))
_SUFFIX = bytes(range(16, 32))
_EXPECTED = _PREFIX + b"\x00" + _SUFFIX
_BAUDS = (115200, 9600)
_RECOVERY_PATTERN = ramp_pattern(256)


class TestBreakReceivedAsZeroByte(PairTestCase):

    def test_break_arrives_as_one_zero_byte(self) -> None:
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
                                f"expected prefix, one 0x00 for the break, "
                                f"suffix "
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
