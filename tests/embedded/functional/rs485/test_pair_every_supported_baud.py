"""Every baud rate the firmware supports, end to end, on an RS485 2-wire
point-to-point link: a 256-byte round trip on every pair at each rate must
come back exactly.

Mirrors functional/common/test_every_supported_baud.py, adapted for this
link's half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring). The rate list is
shared with that file so the two cannot drift apart.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_every_supported_baud.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from functional.common.test_every_supported_baud import SUPPORTED_BAUDS  # noqa: E402
from support import (RS485PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     half_duplex_round_trip, ramp_pattern)

_PATTERN = ramp_pattern(256)


class TestPairEverySupportedBaud(RS485PairTestCase):

    def test_round_trip_at_every_baud(self) -> None:
        try:
            for baud in SUPPORTED_BAUDS:
                for index, near, far in self.each_pair():
                    with self.subTest(baud=baud, pair=index):
                        configure_pair(near, far, baud)
                        received, echoed = half_duplex_round_trip(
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
