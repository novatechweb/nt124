"""Concurrent traffic on all pairs at once, each pair at a different baud
-- catches bugs that only surface when the driver has to juggle different
per-port timing simultaneously, not just one baud at a time (see
test_line_coding.py for the sequential, single-pair-at-a-time sweep, and
test_concurrent_pairs.py for same-baud concurrent traffic).

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_concurrent_mixed_baud.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402

_BAUDS = (230400, 115200, 9600, 1200)
_SIZE = 2048


class TestConcurrentMixedBaud(PairTestCase):

    def test_all_pairs_different_baud(self) -> None:
        pairs = list(self.each_pair())
        baud_for = {index: _BAUDS[index % len(_BAUDS)] for index, _, _ in pairs}
        pattern_for = {index: bytes([0x10 + index]) * _SIZE for index, _, _ in pairs}
        results: dict[int, tuple[bytes, bytes]] = {}
        errors: dict[int, Exception] = {}

        def run_pair(index: int, near, far) -> None:
            try:
                baud = baud_for[index]
                near.configure(baud)
                far.configure(baud)
                results[index] = loopback_round_trip(
                    near, far, pattern_for[index], timeout=10.0)
            except Exception as e:  # surfaced below, not swallowed
                errors[index] = e

        threads = [threading.Thread(target=run_pair, args=(i, near, far))
                   for i, near, far in pairs]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=30)

        try:
            for index, _, _ in pairs:
                with self.subTest(pair=index, baud=baud_for[index]):
                    if index in errors:
                        raise errors[index]
                    received, echoed = results[index]
                    pattern = pattern_for[index]
                    self.assertEqual(echoed, pattern,
                                      f"pair {index} @ {baud_for[index]}: "
                                      f"far side saw wrong data")
                    self.assertEqual(received, pattern,
                                      f"pair {index} @ {baud_for[index]}: "
                                      f"near side got back wrong data")
        finally:
            # Leave every pair back on 115200 -- the baud every other test
            # in this suite uses.
            for index, near, far in pairs:
                near.configure(115200)
                far.configure(115200)


if __name__ == "__main__":
    unittest.main()
