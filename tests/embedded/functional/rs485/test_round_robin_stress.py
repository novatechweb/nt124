"""Extended round-robin stress: many full passes through all 8 ports --
far more than test_broadcast.py's single pass or test_turnaround.py's 5 --
to catch state that only drifts after sustained turn-taking: a counter
overflow, buffer wraparound, or RTS-release timing drift that a short run
wouldn't reach.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_round_robin_stress.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_PASSES = 50


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * 32


class TestRoundRobinStress(RingTestCase):

    def test_many_passes(self) -> None:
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
                            f"{received!r} from port {sender_index}")


if __name__ == "__main__":
    unittest.main()
