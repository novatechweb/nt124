"""Modem-line wiring check for RS232 point-to-point pairs: confirms what
each output drives before any other modem test is trusted. For every pair,
in both directions, with all outputs low to start:

- RTS high must raise the far CTS and the far RI and nothing else;
- DTR high must raise the far DSR and DCD and nothing else;
- nothing may change on the driving port itself, nor on any port of
  another pair;
- every input must return to its starting level when the output is dropped.

The expected mapping is the null-modem harness described in the README:
RTS -> far CTS (+ RI), DTR -> far DSR + DCD. DCD shares DTR with DSR and RI
shares RTS with CTS, so a swap inside one of those groups is not visible
here. The fixture must use the harness cables that carry the RI conductor;
the older premade cables never drive RI, so every pair fails the RI check
with them.

Run directly:
    python3 test_modem_line_wiring.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import (MODEM_INPUTS, PairTestCase, modem_inputs,  # noqa: E402
                     wait_for_input)

EXPECTED = {
    "rts": ("cts", "ri"),
    "dtr": ("dsr", "dcd"),
}
_SETTERS = {"rts": Peer.set_rts, "dtr": Peer.set_dtr}
_SETTLE = 0.6  # lets an unexpected input change arrive after the expected one


def _changed(before: dict[str, bool], after: dict[str, bool]) -> list[str]:
    return [n for n in MODEM_INPUTS if before[n] != after[n]]


class TestModemLineWiring(PairTestCase):

    def _all_ports(self) -> list[Peer]:
        return [p for pair in self.pairs for p in pair]

    def _drive_all_low(self) -> None:
        for p in self._all_ports():
            p.set_rts(False)
            p.set_dtr(False)
        time.sleep(_SETTLE + 0.5)

    def _restore(self) -> None:
        # Peer.open() leaves both asserted; later tests expect that.
        for p in self._all_ports():
            p.set_rts(True)
            p.set_dtr(True)
        time.sleep(_SETTLE)

    def test_outputs_drive_only_the_far_inputs(self) -> None:
        try:
            for index, a, b in self.each_pair():
                for direction, near, far in (("a->b", a, b),
                                             ("b->a", b, a)):
                    for output, expected in EXPECTED.items():
                        with self.subTest(pair=index, direction=direction,
                                          output=output):
                            self._check(index, near, far, output, expected)
        finally:
            self._restore()

    def _check(self, index: int, near: Peer, far: Peer, output: str,
               expected: tuple[str, ...]) -> None:
        self._drive_all_low()
        before = {p.device_path: modem_inputs(p) for p in self._all_ports()}
        label = f"pair {index}: {near.device_path} {output.upper()} high"

        _SETTERS[output](near, True)
        for name in expected:
            wait_for_input(far, name, True)
        time.sleep(_SETTLE)
        during = {p.device_path: modem_inputs(p) for p in self._all_ports()}

        _SETTERS[output](near, False)
        for name in expected:
            wait_for_input(far, name, False)
        time.sleep(_SETTLE)
        after = {p.device_path: modem_inputs(p) for p in self._all_ports()}

        problems = []
        far_hit = _changed(before[far.device_path], during[far.device_path])
        if sorted(far_hit) != sorted(expected):
            problems.append(
                f"far {far.device_path} changed "
                f"{[n.upper() for n in far_hit] or 'nothing'}, expected "
                f"{[n.upper() for n in expected]}")
        for p in self._all_ports():
            if p is far:
                continue
            hit = _changed(before[p.device_path], during[p.device_path])
            if hit:
                who = ("own port" if p is near
                       else "a port that should not have responded")
                problems.append(f"{who} {p.device_path} changed "
                                f"{[n.upper() for n in hit]}")
        stuck = [path for path in before if before[path] != after[path]]
        if stuck:
            problems.append(f"did not return when dropped: {stuck}")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_ri_does_not_follow_dtr(self) -> None:
        # The test above already asserts RI rises with RTS; this pins that
        # DTR alone leaves RI alone, so an RI tied to the wrong output is
        # named directly.
        try:
            for index, a, b in self.each_pair():
                for direction, near, far in (("a->b", a, b),
                                             ("b->a", b, a)):
                    with self.subTest(pair=index, direction=direction):
                        self._drive_all_low()
                        near.set_dtr(True)
                        time.sleep(_SETTLE + 0.5)
                        self.assertFalse(
                            far.ri,
                            f"pair {index} {direction}: far RI "
                            f"{far.device_path} rose with DTR; it should "
                            f"follow RTS")
                        near.set_dtr(False)
        finally:
            self._restore()


if __name__ == "__main__":
    unittest.main()
