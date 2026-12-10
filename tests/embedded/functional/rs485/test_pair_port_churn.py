"""Port-churn stability on an RS485 2-wire point-to-point link: repeatedly
close and reopen each pair's ports -- simulating an application restarting
-- and confirm the link still round-trips cleanly after every reopen.
Catches kernel-driver-side fd/buffer leaks that a test holding ports open
for the whole run wouldn't.

Mirrors functional/common/test_port_churn.py, adapted for this link's
half-duplex electrical nature: half_duplex_round_trip() in place of
loopback_round_trip() (see RS485PairTestCase's docstring). Doesn't subclass
RS485PairTestCase for the same reason the original doesn't subclass
PairTestCase: this test owns each pair's open/close lifecycle itself
(that's the whole point), so it reads wiring/pairs.toml directly rather
than reusing a class-level fixture held open for the whole run.

Requires wiring/pairs.toml, patched for RS485 2-wire point-to-point -- see
wiring/pairs.example.toml.

Run directly:
    python3 test_pair_port_churn.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import load_pairs_wiring, half_duplex_round_trip  # noqa: E402

_CYCLES = 20
_PATTERN = bytes(range(16))


class TestPairPortChurn(unittest.TestCase):

    def test_reopen_cycles(self) -> None:
        wiring = load_pairs_wiring()
        for index, (a, b) in enumerate(wiring):
            with self.subTest(pair=index):
                for cycle in range(_CYCLES):
                    near, far = Peer(a), Peer(b)
                    near.open()
                    far.open()
                    try:
                        near.configure(115200)
                        far.configure(115200)
                        received, echoed = half_duplex_round_trip(
                            near, far, _PATTERN, timeout=2.0)
                        self.assertEqual(echoed, _PATTERN,
                                          f"pair {index} cycle {cycle}: far "
                                          f"side saw {echoed!r} after reopen")
                        self.assertEqual(received, _PATTERN,
                                          f"pair {index} cycle {cycle}: near "
                                          f"side got back {received!r} after reopen")
                    finally:
                        near.close()
                        far.close()


if __name__ == "__main__":
    unittest.main()
