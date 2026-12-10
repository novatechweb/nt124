"""Changing a port's baud rate or frame format must not disturb its modem
outputs: with RTS and DTR held at a level, the far end's CTS, RI, DSR and
DCD must stay at that level through every reconfigure, with no glitch in
between. Checked both held high and held low, since a reconfigure that
reset the outputs would only show up from the low state.

The far inputs are polled continuously rather than read once afterwards, so
a brief glitch that settles back is still caught.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS and RI,
DTR -> far DSR and DCD.

Run directly:
    python3 test_lines_across_reconfigure.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, modem_inputs  # noqa: E402

_FAR_INPUTS = ("cts", "ri", "dsr", "dcd")
_SETTLE = 0.6
_WATCH = 0.5
_POLL = 0.02
_SETTINGS = ((9600, 8, "n", 1),
             (115200, 7, "e", 2),
             (1200, 8, "n", 1),
             (57600, 8, "o", 1),
             (115200, 8, "n", 1))


class TestLinesAcrossReconfigure(PairTestCase):

    def _directions(self):
        for index, a, b in self.each_pair():
            yield index, "a->b", a, b
            yield index, "b->a", b, a

    def _watch_far(self, far, level: bool) -> list[tuple[float, dict]]:
        """Poll the far inputs for _WATCH seconds; return every sample in
        which any of them is not at `level`."""
        bad = []
        start = time.monotonic()
        while time.monotonic() - start < _WATCH:
            seen = modem_inputs(far)
            if any(seen[name] != level for name in _FAR_INPUTS):
                bad.append((round(time.monotonic() - start, 3), seen))
            time.sleep(_POLL)
        return bad

    def test_reconfigure_does_not_move_the_far_inputs(self) -> None:
        for index, direction, near, far in self._directions():
            for level in (True, False):
                with self.subTest(pair=index, direction=direction,
                                  level=level):
                    try:
                        near.set_rts(level)
                        near.set_dtr(level)
                        time.sleep(_SETTLE)
                        for setting in _SETTINGS:
                            near.configure(*setting)
                            bad = self._watch_far(far, level)
                            self.assertEqual(
                                bad, [],
                                f"pair {index} {direction}: far inputs left "
                                f"{level} after reconfiguring the near end "
                                f"to {setting}: {bad[:3]}")
                    finally:
                        near.configure(115200)
                        near.set_rts(True)
                        near.set_dtr(True)
                        time.sleep(_SETTLE)


if __name__ == "__main__":
    unittest.main()
