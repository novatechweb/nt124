"""Reconfigure-under-traffic on an RS485 2-wire point-to-point link:
repeatedly change baud right before a transfer -- no settle delay, no
drain -- and confirm the transfer comes through clean, with no stray bytes
left over from the reconfigure itself.

Mirrors functional/common/test_reconfigure_under_traffic.py, adapted for
this link's half-duplex electrical nature: half_duplex_round_trip() in
place of loopback_round_trip() (see RS485PairTestCase's docstring). This
reconfigures right before a *fresh* transfer, same as the original -- for
reconfiguring mid-transfer instead, see
known_issues/line-coding-change-corrupts-in-flight-dma.md (already filed;
not re-tested here, see project memory
feedback_dont_build_tests_for_already_filed_known_issues.md).

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_reconfigure_under_traffic.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402

_BAUDS = (9600, 115200, 230400, 115200, 19200, 115200)
_PATTERN = bytes(range(16))
_CYCLES = 10


class TestPairReconfigureUnderTraffic(RS485PairTestCase):

    def test_rapid_reconfigure_then_transfer(self) -> None:
        try:
            for index, near, far in self.each_pair():
                with self.subTest(pair=index):
                    for cycle in range(_CYCLES):
                        baud = _BAUDS[cycle % len(_BAUDS)]
                        near.configure(baud)
                        far.configure(baud)
                        received, echoed = half_duplex_round_trip(
                            near, far, _PATTERN, timeout=2.0)
                        self.assertEqual(echoed, _PATTERN,
                                          f"pair {index} cycle {cycle} @ {baud}: "
                                          f"far side saw {echoed!r} right after "
                                          f"reconfigure")
                        self.assertEqual(received, _PATTERN,
                                          f"pair {index} cycle {cycle} @ {baud}: "
                                          f"near side got back {received!r} right "
                                          f"after reconfigure")
        finally:
            # Leave every pair back on 115200 -- the baud every other test
            # in this suite uses.
            for index, near, far in self.each_pair():
                near.configure(115200)
                far.configure(115200)


if __name__ == "__main__":
    unittest.main()
