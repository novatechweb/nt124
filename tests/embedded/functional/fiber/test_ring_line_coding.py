"""Line-coding sanity sweep on the fiber multi-drop ring (ECHO): change
baud/parity/stopbits on every port at once and confirm a small
transmission still reaches exactly the expected receivers at each
setting.

Same concern as functional/rs485/test_line_coding.py, but checked
against this topology's expected_receivers() -- a full sweep repeated
once per sender, rather than a single pair's round trip -- since a
line-coding mismatch introduced only on part of the chain could show up
as a receiver-set-shaped failure here, not just garbled bytes.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master
-- see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_line_coding.py
"""
import sys
import unittest
from pathlib import Path
from typing import Callable

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import FiberRingTestCase  # noqa: E402

_PATTERN = bytes(range(16))


class TestRingLineCoding(FiberRingTestCase):

    def test_baud_sweep(self) -> None:
        # End on 115200 -- the baud every other test in this suite uses.
        for baud in (1200, 9600, 19200, 115200, 230400, 115200):
            self._check_round(lambda p: p.configure(baud), f"baud={baud}")

    def test_parity_sweep(self) -> None:
        # End on "n" -- the default every other test in this suite uses.
        for parity in ("n", "o", "e", "n"):
            self._check_round(
                lambda p, parity=parity: p.configure(115200, parity=parity),
                f"parity={parity}")

    def test_stopbits_sweep(self) -> None:
        # End on 1.0 -- the default every other test in this suite uses.
        for stopbits in (1.0, 1.5, 2.0, 1.0):
            self._check_round(
                lambda p, stopbits=stopbits: p.configure(115200, stopbits=stopbits),
                f"stopbits={stopbits}")

    def _check_round(self, configure: Callable[[Peer], None], label: str) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            configure(p)

        for sender_index, _ in ports:
            with self.subTest(label=label, sender=sender_index):
                pattern = bytes([sender_index]) + _PATTERN
                expected = self.expected_receivers(sender_index)

                self.clear_all()
                self.speak(sender_index, pattern)

                for receiver_index in expected:
                    if receiver_index == sender_index:
                        continue
                    with self.subTest(label=label, sender=sender_index,
                                       receiver=receiver_index):
                        received = self.take(receiver_index, len(pattern),
                                              timeout=3.0)
                        self.assertEqual(
                            received, pattern,
                            f"{label}: port {receiver_index} didn't cleanly "
                            f"receive from sender {sender_index} "
                            f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
