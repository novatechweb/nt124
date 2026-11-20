"""Back-to-back turnaround: each port takes its turn immediately after the
previous one finishes, with no settle delay deliberately inserted between
turns, cycling through all 8 ports for several passes. Real RS485 buses
can need a minimum turnaround time for the previous driver to fully
release the line before the next one safely takes over; this checks
whether rapid turn-taking corrupts anything when no extra gap is added
beyond whatever naturally elapses while confirming the prior
transmission landed.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_turnaround.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_PASSES = 5


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * 64


class TestTurnaround(RingTestCase):

    def test_back_to_back_turns_no_settle_delay(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for pass_num in range(_PASSES):
            for sender_index, sender in ports:
                self.clear_all()

                pattern = _pattern_for(sender_index)
                receivers = [(i, p) for i, p in ports if i != sender_index]
                results = broadcast_round(sender, receivers, pattern, timeout=1.0,
                                           case=self)

                for receiver_index, received in results.items():
                    with self.subTest(pass_num=pass_num, sender=sender_index,
                                       receiver=receiver_index):
                        self.assertEqual(
                            received, pattern,
                            f"pass {pass_num}: port {receiver_index} saw "
                            f"{received!r} right after port {sender_index}'s "
                            f"turn ended and the next began")


if __name__ == "__main__":
    unittest.main()
