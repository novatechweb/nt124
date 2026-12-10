"""Long streams with every frame format that isn't plain 8N1, on the RS485
2-wire point-to-point pairs: 7 and 8 data bits, parity, and 1, 1.5 or 2
stop bits, across slow to fast bauds.

Mirrors functional/common/test_frame_formats.py (same formats, bauds,
sizes and environment variables -- see its docstring for why these formats
matter), adapted for this link's half-duplex electrical nature:
half_duplex_round_trip() in place of loopback_round_trip() (see
RS485PairTestCase's docstring).

On a shared 2-wire pair the `dir` pin is what releases the bus after a
transmit, and its delay is computed from the frame length
(tx_empty_delay_ms() in uart.c). A delay too short cuts off the last frame
of a burst; this is the mode where that delay matters most.

half_duplex_round_trip() sends near->far and then far->near, so one round
trip per format and baud already exercises both directions of the link and
both ends as transmitters. The full-duplex test needs a second, reversed
round for that.

Not covered here: 5- and 6-bit data and 7N1, which the firmware turns into
8-bit frames (known_issues/databits-switch-silently-substitutes-unsupported-
values.md), and 9 data bits, which pyserial can't request.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Narrow a run with environment variables, to repeat just what failed:
    NT124_FORMAT_BAUDS=1200,2400   NT124_FORMAT_PARITY=e,o
    NT124_FORMAT_DATABITS=7        NT124_FORMAT_SECONDS=3

Run directly:
    python3 test_pair_frame_formats.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

# Shared with the full-duplex test so the two cover the same formats.
from functional.common.test_frame_formats import (  # noqa: E402
    _BAUDS, _FORMATS, _MAX_SIZE, _TARGET_SECONDS, _pattern_for)
from support import (RS485PairTestCase, check_pair_round,  # noqa: E402
                     configure_pair, half_duplex_round_trip)


def _round_trip_pairs(pairs, pattern: bytes, timeout: float):
    """half_duplex_round_trip() on every (index, near, far) at the same time,
    one thread per pair. Returns ({index: (received, echoed)},
    {index: exception}); an exception on one pair never hides another's."""
    results: dict[int, tuple[bytes, bytes]] = {}
    errors: dict[int, Exception] = {}

    def run(index: int, near, far) -> None:
        try:
            results[index] = half_duplex_round_trip(
                near, far, pattern, timeout=timeout)
        except Exception as e:  # surfaced by the caller, not swallowed
            errors[index] = e

    threads = [threading.Thread(target=run, args=p, daemon=True)
               for p in pairs]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results, errors


class TestPairFrameFormats(RS485PairTestCase):

    def test_frame_formats_round_trip(self) -> None:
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

                    results, errors = _round_trip_pairs(
                        pairs, pattern, timeout=10.0)
                    for index, near, far in pairs:
                        label = (f"pair {index} @ {baud} "
                                 f"{fmt.databits}{fmt.parity.upper()}"
                                 f"{fmt.stopbits}")
                        with self.subTest(baud=baud,
                                          databits=fmt.databits,
                                          parity=fmt.parity,
                                          stopbits=fmt.stopbits,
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
