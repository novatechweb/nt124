"""Line-coding sweep on the shared bus: change baud/parity/stopbits on
every port and confirm a broadcast still gets through cleanly at each
setting (mirrors functional/common/test_line_coding.py for point-to-point
pairs).

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_line_coding.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, broadcast_round  # noqa: E402

_PATTERN = bytes(range(16))


class TestLineCoding(RingTestCase):

    def _check(self, label: str) -> None:
        ports = list(self.each_port())
        for sender_index, sender in ports:
            self.clear_all()

            receivers = [(i, p) for i, p in ports if i != sender_index]
            results = broadcast_round(sender, receivers, _PATTERN, case=self)

            for receiver_index, received in results.items():
                with self.subTest(setting=label, sender=sender_index,
                                   receiver=receiver_index):
                    self.assertEqual(received, _PATTERN,
                                      f"{label}: port {receiver_index} saw "
                                      f"{received!r} from port {sender_index}")

    def test_baud_sweep(self) -> None:
        # End on 115200 -- the baud every other test in this suite uses.
        for baud in (1200, 9600, 19200, 115200, 230400, 115200):
            for _, p in self.each_port():
                p.configure(baud)
            self._check(f"baud={baud}")

    def test_parity_sweep(self) -> None:
        # End on "n" -- the default every other test in this suite uses.
        for parity in ("n", "o", "e", "n"):
            for _, p in self.each_port():
                p.configure(115200, parity=parity)
            self._check(f"parity={parity}")

    def test_stopbits_sweep(self) -> None:
        # End on 1.0 -- the default every other test in this suite uses.
        for stopbits in (1.0, 1.5, 2.0, 1.0):
            for _, p in self.each_port():
                p.configure(115200, stopbits=stopbits)
            self._check(f"stopbits={stopbits}")


if __name__ == "__main__":
    unittest.main()
