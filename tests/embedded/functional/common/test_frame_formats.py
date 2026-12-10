"""Long streams with every frame format that isn't plain 8N1: 7 and 8 data
bits, parity, and 1, 1.5 or 2 stop bits, across slow to fast bauds.

The firmware derives two things from the frame length: how long the dir pin
and the TX-empty notification wait after the last byte is loaded
(tx_empty_delay_ms() in uart.c), and which idle-timer value flushes a
partial RX packet (tim_table[]). Both used to assume 10-bit 8N1 frames. A
frame with parity and two stop bits is 12 bits, 20% longer, so a delay sized
for 10 bits cuts off the last frame of a burst: the last byte came back with
bit 7 set. The other stream test (test_slow_baud_stream.py) only covers 8N1.

Each combination is a continuous ramp stream, both directions on every pair
at once, sized to take roughly _TARGET_SECONDS on the wire (capped at
_MAX_SIZE bytes, so the fast bauds are short). 7-bit formats use a payload
below 0x80, since the eighth bit isn't carried.

Not covered here: 5- and 6-bit data and 7N1, which the firmware turns into
8-bit frames (known_issues/databits-switch-silently-substitutes-unsupported-
values.md), and 9 data bits, which pyserial can't request.

Narrow a run with environment variables, to repeat just what failed:
    NT124_FORMAT_BAUDS=1200,2400   NT124_FORMAT_PARITY=e,o
    NT124_FORMAT_DATABITS=7        NT124_FORMAT_SECONDS=3

Run directly:
    python3 test_frame_formats.py
"""
import os
import sys
import unittest
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, check_pair_round, configure_pair,  # noqa: E402
                     ramp_pattern, round_trip_pairs_concurrently)


class _Format(NamedTuple):
    databits: int
    parity: str
    stopbits: float
    frame_bits: int  # wire bits per frame, including the start bit


_BAUDS = tuple(int(b) for b in os.environ.get(
    "NT124_FORMAT_BAUDS", "1200,2400,4800,9600,19200,115200").split(","))
_PARITIES = os.environ.get("NT124_FORMAT_PARITY", "e,n,o").split(",")
_DATABITS = tuple(int(d) for d in os.environ.get(
    "NT124_FORMAT_DATABITS", "7,8").split(","))
_FORMATS = tuple(f for f in (
    _Format(8, "e", 1.0, 11),
    _Format(8, "n", 2.0, 11),
    _Format(8, "e", 2.0, 12),
    _Format(8, "o", 1.5, 12),
    _Format(7, "e", 1.0, 10),
    _Format(7, "o", 1.0, 10),
    _Format(7, "e", 2.0, 11),
) if f.parity in _PARITIES and f.databits in _DATABITS)
_TARGET_SECONDS = float(os.environ.get("NT124_FORMAT_SECONDS", "6"))
_MAX_SIZE = 4096
_SEVEN_BIT_PERIOD = 127  # prime, and every value fits in 7 bits


def _pattern_for(databits: int, size: int) -> bytes:
    if databits == 7:
        return ramp_pattern(size, period=_SEVEN_BIT_PERIOD)
    return ramp_pattern(size)


class TestFrameFormats(PairTestCase):

    def test_frame_formats_both_directions(self) -> None:
        pairs = list(self.each_pair())
        try:
            for fmt in _FORMATS:
                for baud in _BAUDS:
                    size = min(_MAX_SIZE, int(
                        baud * _TARGET_SECONDS // fmt.frame_bits))
                    pattern = _pattern_for(fmt.databits, size)
                    for _, near, far in pairs:
                        configure_pair(near, far, baud, databits=fmt.databits,
                                       parity=fmt.parity,
                                       stopbits=fmt.stopbits)

                    for direction, ordered in (
                            ("a->b", pairs),
                            ("b->a", [(i, far, near)
                                      for i, near, far in pairs])):
                        results, errors = round_trip_pairs_concurrently(
                            ordered, pattern, timeout=10.0)
                        for index, near, far in ordered:
                            label = (f"pair {index} {direction} @ {baud} "
                                     f"{fmt.databits}{fmt.parity.upper()}"
                                     f"{fmt.stopbits}")
                            with self.subTest(baud=baud,
                                              databits=fmt.databits,
                                              parity=fmt.parity,
                                              stopbits=fmt.stopbits,
                                              direction=direction,
                                              pair=index):
                                check_pair_round(
                                    self, label, near, far, pattern,
                                    results.get(index), errors.get(index))
        finally:
            # End on 115200 8N1 -- what every other test in this suite uses.
            for _, near, far in pairs:
                near.configure(115200)
                far.configure(115200)


if __name__ == "__main__":
    unittest.main()
