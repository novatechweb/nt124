"""Back-to-back turnaround on the fiber multi-drop ring (ECHO): each port
takes its turn immediately after the previous one finishes, cycling
through every port for several passes. Mirrors
functional/rs485/test_turnaround.py, adapted for the ring's asymmetric
topology: receivers come from fiber_expected_receivers() instead of
"every other port on the bus".

Unlike RS485's shared bus, there's no separate electrical "line release"
concern here to characterize -- speak()'s own drain()-before-RTS-release
(see FiberRingTestCase's docstring) is what already guarantees the
previous turn's bytes are genuinely off the wire before the next turn's
RTS assert. This checks whether that's actually sufficient in practice,
with no additional deliberate gap inserted beyond it.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master --
see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_turnaround.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_PASSES = 5


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * 64


class TestRingTurnaround(FiberRingTestCase):

    def test_back_to_back_turns_no_settle_delay(self) -> None:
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
                            f"{received!r} right after port {sender_index}'s "
                            f"turn ended and the next began")


if __name__ == "__main__":
    unittest.main()
