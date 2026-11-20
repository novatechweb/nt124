"""Reconfigure-under-traffic: repeatedly change baud right before a
transfer -- no settle delay, no drain -- and confirm the transfer comes
through clean, with no stray bytes left over from the reconfigure itself.

The firmware has had a real bug in this family before: SET_LINE_CODING
used to emit a spurious idle-frame byte on every reconfigure (see
tests/README.md). This checks the kernel-driver path for the same class
of issue, rather than test_line_coding.py's steady-state sweep (which
settles between each read via loopback_round_trip's own round-trip
latency, so it wouldn't necessarily catch a one-off glitch byte emitted
right at the reconfigure boundary).

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_reconfigure_under_traffic.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402

_BAUDS = (9600, 115200, 230400, 115200, 19200, 115200)
_PATTERN = bytes(range(16))
_CYCLES = 10


class TestReconfigureUnderTraffic(PairTestCase):

    def test_rapid_reconfigure_then_transfer(self) -> None:
        try:
            for index, near, far in self.each_pair():
                with self.subTest(pair=index):
                    for cycle in range(_CYCLES):
                        baud = _BAUDS[cycle % len(_BAUDS)]
                        near.configure(baud)
                        far.configure(baud)
                        received, echoed = loopback_round_trip(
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
