"""Opening a port asserts its outputs and closing it drops them, as seen by
the far end: while one end is closed the other's CTS, RI, DSR and DCD must
be low, and reopening must bring all four back. A port that stayed asserted
after close would look like a live device to whatever is wired to it.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS and RI,
DTR -> far DSR and DCD. The close behaviour is the kernel driver's, so a
failure here may be in the driver rather than the firmware.

Run directly:
    python3 test_open_close_lines.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, modem_inputs, wait_for_input  # noqa: E402

_FAR_INPUTS = ("cts", "ri", "dsr", "dcd")
_CYCLES = 3


class TestOpenCloseLines(PairTestCase):

    def _directions(self):
        for index, a, b in self.each_pair():
            yield index, "a->b", a, b
            yield index, "b->a", b, a

    def test_closing_drops_and_reopening_restores_the_far_inputs(self) -> None:
        for index, direction, near, far in self._directions():
            with self.subTest(pair=index, direction=direction):
                try:
                    for cycle in range(_CYCLES):
                        near.close()
                        for name in _FAR_INPUTS:
                            self.assertTrue(
                                wait_for_input(far, name, False),
                                f"pair {index} {direction} cycle {cycle}: "
                                f"far {name} still high after the near end "
                                f"closed ({modem_inputs(far)})")

                        near.open()
                        for name in _FAR_INPUTS:
                            self.assertTrue(
                                wait_for_input(far, name, True),
                                f"pair {index} {direction} cycle {cycle}: "
                                f"far {name} not high after the near end "
                                f"reopened ({modem_inputs(far)})")
                finally:
                    # The far end must see a live port again for later tests.
                    if near._ser is None:
                        near.open()


if __name__ == "__main__":
    unittest.main()
