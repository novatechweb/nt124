"""Asymmetric ("noisy neighbor") load across RS485 2-wire point-to-point
pairs: one pair runs continuous saturated traffic while the others do
light, intermittent small transfers at the same time. test_pair_concurrent.py
only exercises every pair doing one equal-sized burst together -- this
checks an unbalanced load pattern, where a quiet pair's small transactions
shouldn't be corrupted or starved by a neighboring pair hammering its own,
electrically separate link.

Mirrors functional/common/test_noisy_neighbor.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring). Each pair is
still its own electrically separate link, so the "noise" here is about
driver/USB-level contention across ports, not electrical contention the
way two senders on the *same* pair would be.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_noisy_neighbor.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS485PairTestCase, half_duplex_round_trip  # noqa: E402

_DURATION = 5.0          # seconds the noisy pair stays saturated
_NOISY_CHUNK = 4096
_QUIET_PATTERN = bytes(range(16))
_QUIET_INTERVAL = 0.3    # seconds between the quiet pairs' small transfers


class TestPairNoisyNeighbor(RS485PairTestCase):

    def test_quiet_pairs_unaffected_by_saturated_pair(self) -> None:
        pairs = list(self.each_pair())
        if len(pairs) < 2:
            self.skipTest("need at least 2 pairs for this test")

        noisy_index, noisy_near, noisy_far = pairs[0]
        quiet_pairs = pairs[1:]
        for _, near, far in pairs:
            near.configure(115200)
            far.configure(115200)

        stop = threading.Event()
        noisy_errors: list[Exception] = []

        def saturate() -> None:
            fill = bytes([0x10 + noisy_index]) * _NOISY_CHUNK
            try:
                while not stop.is_set():
                    received, echoed = half_duplex_round_trip(
                        noisy_near, noisy_far, fill, timeout=3.0)
                    if received != fill or echoed != fill:
                        raise AssertionError(
                            f"pair {noisy_index}: corrupted under sustained load")
            except Exception as e:  # surfaced below, not swallowed
                noisy_errors.append(e)

        t = threading.Thread(target=saturate, daemon=True)
        t.start()
        try:
            deadline = time.monotonic() + _DURATION
            while time.monotonic() < deadline:
                for index, near, far in quiet_pairs:
                    with self.subTest(pair=index):
                        received, echoed = half_duplex_round_trip(
                            near, far, _QUIET_PATTERN, timeout=2.0)
                        self.assertEqual(echoed, _QUIET_PATTERN,
                                          f"pair {index}: far side corrupted "
                                          f"while pair {noisy_index} was saturated")
                        self.assertEqual(received, _QUIET_PATTERN,
                                          f"pair {index}: near side corrupted "
                                          f"while pair {noisy_index} was saturated")
                time.sleep(_QUIET_INTERVAL)
        finally:
            stop.set()
            t.join(timeout=_DURATION + 5)
        if noisy_errors:
            raise noisy_errors[0]


if __name__ == "__main__":
    unittest.main()
