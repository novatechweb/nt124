"""Extended round-robin stress on the fiber multi-drop ring (ECHO): many
full passes through every port -- far more than a single topology check
reaches -- to catch state that only drifts after sustained turn-taking: a
counter overflow, buffer wraparound, or RTS-release timing drift that a
short run wouldn't reach. Mirrors
functional/rs485/test_round_robin_stress.py, adapted for the ring's
asymmetric topology: receivers come from fiber_expected_receivers()
instead of "every other port on the bus".

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master --
see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_round_robin_stress.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_PASSES = 50


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * 32


class TestRingRoundRobinStress(FiberRingTestCase):

    def test_many_passes(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)

        for pass_num in range(_PASSES):
            for sender_index, _ in ports:
                pattern = _pattern_for(sender_index)
                expected_receivers = self.expected_receivers(sender_index)

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index in expected_receivers:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(pass_num=pass_num, sender=sender_index,
                                       receiver=receiver_index):
                        received = self.take(receiver_index, len(pattern),
                                              timeout=1.0)
                        self.assertEqual(
                            received, pattern,
                            f"pass {pass_num}: port {receiver_index} saw "
                            f"{received!r} from port {sender_index}")


if __name__ == "__main__":
    unittest.main()
