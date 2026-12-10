"""Concurrent traffic on all RS485 2-wire point-to-point pairs at once:
each pair gets a distinct, recognizable fill byte so cross-talk between
pairs (not just simple corruption) would show up as foreign bytes in the
wrong pair's data, not just a length mismatch.

Mirrors functional/common/test_concurrent_pairs.py, adapted for this
link's half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring) for each pair's
own round trip. Running multiple pairs' round trips concurrently is still
fine -- each pair is its own electrically separate 2-wire link, so there's
no contention *between* pairs, only within one pair's own two ends (which
half_duplex_round_trip() already serializes).

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_concurrent.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402

_SIZE = 4096


class TestPairConcurrent(RS485PairTestCase):

    def test_all_pairs_simultaneous(self) -> None:
        pairs = list(self.each_pair())
        patterns = {index: bytes([0x10 + index]) * _SIZE for index, _, _ in pairs}
        results: dict[int, tuple[bytes, bytes]] = {}
        errors: dict[int, Exception] = {}

        def run_pair(index: int, near, far) -> None:
            try:
                near.configure(115200)
                far.configure(115200)
                results[index] = half_duplex_round_trip(
                    near, far, patterns[index], timeout=5.0)
            except Exception as e:  # surfaced below, not swallowed
                errors[index] = e

        threads = [threading.Thread(target=run_pair, args=(i, near, far))
                   for i, near, far in pairs]
        for t in threads:
            t.start()
        for t in threads:
            t.join(timeout=30)

        for index, _, _ in pairs:
            with self.subTest(pair=index):
                if index in errors:
                    raise errors[index]
                received, echoed = results[index]
                pattern = patterns[index]
                self.assertEqual(echoed, pattern,
                                  f"pair {index}: far side saw wrong data "
                                  f"while other pairs were active -- "
                                  f"possible cross-talk")
                self.assertEqual(received, pattern,
                                  f"pair {index}: near side got back wrong "
                                  f"data while other pairs were active -- "
                                  f"possible cross-talk")


if __name__ == "__main__":
    unittest.main()
