"""Basic line-coding sanity sweep: change baud/parity on both ends of a
pair and confirm a small round trip still gets through cleanly at each
setting. Unlike tests/functional/test_RS232_line_coding_*.py (which drive
SET_LINE_CODING directly as a raw USB control transfer to probe edge
cases), this suite only has the standard termios interface the kernel
driver exposes, so this stays a sanity check rather than an edge-case
probe.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_line_coding.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, loopback_round_trip  # noqa: E402

_PATTERN = bytes(range(16))


class TestLineCoding(PairTestCase):

    def test_baud_sweep(self) -> None:
        # End on 115200 -- the baud every other test in this suite uses.
        for baud in (1200, 9600, 19200, 115200, 230400, 115200):
            for index, near, far in self.each_pair():
                with self.subTest(baud=baud, pair=index):
                    near.configure(baud)
                    far.configure(baud)
                    received, echoed = loopback_round_trip(near, far, _PATTERN)
                    self.assertEqual(echoed, _PATTERN, f"pair {index} @ {baud}: far "
                                                         f"side only saw {echoed!r}")
                    self.assertEqual(received, _PATTERN, f"pair {index} @ {baud}: "
                                                           f"near side got back {received!r}")

    def test_parity_sweep(self) -> None:
        # End on "n" -- the default every other test in this suite uses.
        for parity in ("n", "o", "e", "n"):
            for index, near, far in self.each_pair():
                with self.subTest(parity=parity, pair=index):
                    near.configure(115200, parity=parity)
                    far.configure(115200, parity=parity)
                    received, echoed = loopback_round_trip(near, far, _PATTERN)
                    self.assertEqual(echoed, _PATTERN, f"pair {index} parity={parity}: "
                                                         f"far side only saw {echoed!r}")
                    self.assertEqual(received, _PATTERN, f"pair {index} parity={parity}: "
                                                           f"near side got back {received!r}")

    def test_stopbits_sweep(self) -> None:
        # End on 1.0 -- the default every other test in this suite uses.
        for stopbits in (1.0, 1.5, 2.0, 1.0):
            for index, near, far in self.each_pair():
                with self.subTest(stopbits=stopbits, pair=index):
                    near.configure(115200, stopbits=stopbits)
                    far.configure(115200, stopbits=stopbits)
                    received, echoed = loopback_round_trip(near, far, _PATTERN)
                    self.assertEqual(echoed, _PATTERN, f"pair {index} stopbits="
                                                         f"{stopbits}: far side only "
                                                         f"saw {echoed!r}")
                    self.assertEqual(received, _PATTERN, f"pair {index} stopbits="
                                                           f"{stopbits}: near side got "
                                                           f"back {received!r}")


if __name__ == "__main__":
    unittest.main()
