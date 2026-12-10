"""Concurrent traffic on all pairs at once: each pair gets a distinct,
recognizable fill byte so cross-talk between pairs (not just simple
corruption) would show up as foreign bytes in the wrong pair's data, not
just a length mismatch.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_concurrent_pairs.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402

_SIZE = 4096


class TestConcurrentPairs(PairTestCase):

    def test_all_pairs_simultaneous(self) -> None:
        pairs = list(self.each_pair())
        patterns = {index: bytes([0x10 + index]) * _SIZE for index, _, _ in pairs}
        results: dict[int, tuple[bytes, bytes]] = {}
        errors: dict[int, Exception] = {}

        def run_pair(index: int, near, far) -> None:
            try:
                near.configure(115200)
                far.configure(115200)
                results[index] = loopback_round_trip(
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
