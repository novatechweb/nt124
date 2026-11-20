"""Long continuous streams at slow bauds, both directions on every pair at
once.

Every other bulk test here runs at 115200. The slow bauds are where a
frame is on the wire longest, so any logic that decides "the transmitter is
done" from a timer rather than the hardware (the `dir` pin release,
tx_empty_delay[] in uart.c) has the most room to be wrong: it only shows up
as data cut off mid-stream when packets keep arriving just in time (fixed
in firmware commit 6eb01e9).

The payload is a non-repeating ramp (support.ramp_pattern), so a lost,
duplicated or shifted byte shows up as a jump at a specific offset rather
than being invisible in a run of identical bytes. Each stream is sized to
take roughly _TARGET_SECONDS on the wire, capped at _MAX_SIZE.

Run directly:
    python3 test_slow_baud_stream.py
"""
import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, check_pair_round, configure_pair,  # noqa: E402
                     ramp_pattern, round_trip_pairs_concurrently)

# NT124_STREAM_BAUDS=4800 limits a run to one baud, e.g. for a short
# logic-analyzer capture.
_BAUDS = tuple(int(b) for b in os.environ.get(
    "NT124_STREAM_BAUDS", "1200,2400,4800,9600").split(","))
# NT124_RAMP_START=85 starts the ramp at that value, to tell a corruption at
# a fixed offset from one that follows a particular byte value.
_RAMP_START = int(os.environ.get("NT124_RAMP_START", "0"))
# NT124_STREAM_PAIRS=0 (or 0,2) runs only those pair indexes, to tell a
# per-port problem from an interaction between ports running together.
_PAIRS = os.environ.get("NT124_STREAM_PAIRS")
_PAIR_INDEXES = (None if _PAIRS is None
                 else {int(p) for p in _PAIRS.split(",")})
_TARGET_SECONDS = 10
_MAX_SIZE = 4096
_BITS_PER_FRAME = 10  # 8N1
_ECHO_HOLDBACK = 90


def _size_for(baud: int) -> int:
    return min(_MAX_SIZE, baud * _TARGET_SECONDS // _BITS_PER_FRAME)


class TestSlowBaudStream(PairTestCase):

    def _stream(self, echo_holdback: int) -> None:
        pairs = [p for p in self.each_pair()
                 if _PAIR_INDEXES is None or p[0] in _PAIR_INDEXES]
        try:
            for baud in _BAUDS:
                pattern = ramp_pattern(
                    _size_for(baud) + _RAMP_START)[_RAMP_START:]
                for _, near, far in pairs:
                    configure_pair(near, far, baud)

                for direction, ordered in (
                        ("a->b", pairs),
                        ("b->a", [(i, far, near) for i, near, far in pairs])):
                    results, errors = round_trip_pairs_concurrently(
                        ordered, pattern, timeout=10.0,
                        echo_holdback=echo_holdback)
                    for index, near, far in ordered:
                        with self.subTest(baud=baud, direction=direction,
                                          pair=index):
                            check_pair_round(
                                self, f"pair {index} {direction} @ {baud}",
                                near, far, pattern,
                                results.get(index), errors.get(index))
        finally:
            # End on 115200 -- the baud every other test in this suite uses.
            for _, near, far in pairs:
                near.configure(115200)
                far.configure(115200)

    def test_immediate_echo(self) -> None:
        # The far side relays each chunk as soon as it arrives, so its TX
        # idles briefly whenever the host is a little late (store-and-
        # forward at the same baud has no slack).
        self._stream(echo_holdback=0)

    def test_held_back_echo(self) -> None:
        # The far side holds back ~3 USB packets of cushion, so its TX
        # never runs dry mid-stream. If this passes where
        # test_immediate_echo fails, the problem is in restarting TX after
        # an idle gap, not in streaming.
        self._stream(echo_holdback=_ECHO_HOLDBACK)


if __name__ == "__main__":
    unittest.main()
