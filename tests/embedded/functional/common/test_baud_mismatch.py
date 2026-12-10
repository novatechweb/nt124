"""Baud mismatch on a point-to-point pair: one end is deliberately set to a
different baud than the other. The expected, boring outcome is that the
misconfigured receiver gets garbled or missing data -- not a hang, and
never a false clean match -- that the other pairs are completely
unaffected while it lasts, and that the pair works again as soon as the
two ends agree. Both orientations are tried: a faster sender into a slower
receiver and the reverse.

The pair-topology counterpart of functional/fiber/test_ring_baud_mismatch.py.

Run directly:
    python3 test_baud_mismatch.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     drain, loopback_round_trip, ramp_pattern, write_chunked)

_FAST = 115200
_SLOW = 9600
_MISMATCH_PATTERN = ramp_pattern(256)
_CLEAN_PATTERN = ramp_pattern(512)


class TestBaudMismatch(PairTestCase):

    def test_mismatched_receiver_gets_garbage_others_unaffected(self) -> None:
        pairs = list(self.each_pair())
        if len(pairs) < 2:
            self.skipTest("needs at least 2 pairs to check isolation")

        try:
            for sender_baud, receiver_baud in ((_FAST, _SLOW), (_SLOW, _FAST)):
                for index, a, b in pairs:
                    with self.subTest(sender_baud=sender_baud,
                                      receiver_baud=receiver_baud, pair=index):
                        for _, near, far in pairs:
                            configure_pair(near, far, _FAST)
                        a.configure(sender_baud)
                        b.configure(receiver_baud)
                        drain(b)
                        drain(a)

                        write_chunked(a, _MISMATCH_PATTERN)
                        a.drain()
                        received = b.read_until_quiet(quiet=0.5, max_wait=3.0)

                        # Not a hang (read_until_quiet always returns) and
                        # not a false clean match.
                        self.assertNotEqual(
                            received, _MISMATCH_PATTERN,
                            f"pair {index}: receiver at {receiver_baud} "
                            f"decoded {sender_baud} data correctly anyway")

                        # Every other pair must be untouched meanwhile.
                        for other, near, far in pairs:
                            if other == index:
                                continue
                            back, echoed = loopback_round_trip(
                                near, far, _CLEAN_PATTERN)
                            self.assertEqual(
                                echoed, _CLEAN_PATTERN,
                                f"pair {other} was disturbed by pair "
                                f"{index}'s mismatch "
                                f"({describe_mismatch(_CLEAN_PATTERN, echoed)})")
                            self.assertEqual(back, _CLEAN_PATTERN,
                                              f"pair {other}'s echo "
                                              f"disturbed")

                        # And the mismatched pair recovers once they agree.
                        configure_pair(a, b, _FAST)
                        back, echoed = loopback_round_trip(a, b, _CLEAN_PATTERN)
                        self.assertEqual(
                            echoed, _CLEAN_PATTERN,
                            f"pair {index} didn't recover once the bauds "
                            f"matched again "
                            f"({describe_mismatch(_CLEAN_PATTERN, echoed)})")
        finally:
            for _, near, far in pairs:
                near.configure(_FAST)
                far.configure(_FAST)


if __name__ == "__main__":
    unittest.main()
