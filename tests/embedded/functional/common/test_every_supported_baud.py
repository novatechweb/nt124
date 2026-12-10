"""Every baud rate the firmware supports, end to end: a 256-byte round trip
on every pair at each rate must come back exactly. The rates are the
firmware's own table (baud_list[] in src/project/uart/uart.c), which also
holds a separate RX idle-timer entry per rate, so a wrong entry for one
rate would pass any test that only visits a few of them.

256 bytes covers every byte value and spans about nine RX packets (a packet
carries 29 payload bytes), so it crosses packet and timer boundaries rather
than fitting in one. test_line_coding.py only visits five of these rates and
with 16 bytes, which is why this exists.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_every_supported_baud.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     loopback_round_trip, ramp_pattern)

# Keep in step with baud_list[] in src/project/uart/uart.c.
SUPPORTED_BAUDS = (1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400,
                   57600, 115200, 230400)
_PATTERN = ramp_pattern(256)


class TestEverySupportedBaud(PairTestCase):

    def test_round_trip_at_every_baud(self) -> None:
        try:
            for baud in SUPPORTED_BAUDS:
                for index, near, far in self.each_pair():
                    with self.subTest(baud=baud, pair=index):
                        configure_pair(near, far, baud)
                        received, echoed = loopback_round_trip(
                            near, far, _PATTERN)
                        self.assertEqual(
                            echoed, _PATTERN,
                            f"pair {index} @ {baud}: far side saw wrong data "
                            f"({describe_mismatch(_PATTERN, echoed)})")
                        self.assertEqual(
                            received, _PATTERN,
                            f"pair {index} @ {baud}: near side got back wrong "
                            f"data ({describe_mismatch(_PATTERN, received)})")
        finally:
            # 115200 is the baud every other test starts from.
            for index, near, far in self.each_pair():
                configure_pair(near, far, 115200)


if __name__ == "__main__":
    unittest.main()
