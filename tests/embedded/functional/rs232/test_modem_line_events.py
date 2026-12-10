"""Modem-line status updates: every output change must reach the far end's
input, repeatedly, however fast it is toggled, and finish on the right
level. The firmware coalesces and rate-limits status updates (ctrl_delay),
so these check that nothing is lost on the way or left stale.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS and RI,
DTR -> far DSR and DCD.

Run directly:
    python3 test_modem_line_events.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     ramp_pattern, tx_one_way, wait_for_input)

_FOLLOW = (("rts", Peer.set_rts, ("cts", "ri")),
           ("dtr", Peer.set_dtr, ("dsr", "dcd")))
_CYCLES = 10
_BURST = 50
_TOGGLE_PERIOD = 0.02


class TestModemLineEvents(PairTestCase):

    def setUp(self) -> None:
        self._set_all(False)
        time.sleep(1.0)

    def tearDown(self) -> None:
        # Peer.open() leaves both asserted; later tests expect that.
        self._set_all(True)
        time.sleep(0.6)

    def _set_all(self, value: bool) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rts(value)
                p.set_dtr(value)

    def _directions(self):
        for index, a, b in self.each_pair():
            yield index, "a->b", a, b
            yield index, "b->a", b, a

    def test_every_change_is_seen_at_the_far_end(self) -> None:
        for index, direction, near, far in self._directions():
            for output, setter, inputs in _FOLLOW:
                with self.subTest(pair=index, direction=direction,
                                  output=output):
                    for cycle in range(_CYCLES):
                        setter(near, True)
                        for name in inputs:
                            self.assertTrue(
                                wait_for_input(far, name, True),
                                f"pair {index} {direction}: far "
                                f"{name.upper()} did not rise, cycle "
                                f"{cycle}")
                        setter(near, False)
                        for name in inputs:
                            self.assertTrue(
                                wait_for_input(far, name, False),
                                f"pair {index} {direction}: far "
                                f"{name.upper()} did not fall, cycle "
                                f"{cycle}")

    def test_burst_toggle_ends_on_the_last_level(self) -> None:
        for index, direction, near, far in self._directions():
            for output, setter, inputs in _FOLLOW:
                for final in (True, False):
                    with self.subTest(pair=index, direction=direction,
                                      output=output, final=final):
                        for i in range(_BURST):
                            setter(near, bool(i % 2))
                        setter(near, final)
                        for name in inputs:
                            self.assertTrue(
                                wait_for_input(far, name, final, 3.0),
                                f"pair {index} {direction}: far "
                                f"{name.upper()} is not {final} after a "
                                f"{_BURST}-change burst on "
                                f"{output.upper()}")
                        # Back to low for the next subtest's baseline.
                        setter(near, False)
                        for name in inputs:
                            wait_for_input(far, name, False, 3.0)

    def test_both_outputs_together(self) -> None:
        for index, direction, near, far in self._directions():
            with self.subTest(pair=index, direction=direction):
                near.set_rts(True)
                near.set_dtr(True)
                for name in ("cts", "ri", "dsr", "dcd"):
                    self.assertTrue(
                        wait_for_input(far, name, True),
                        f"pair {index} {direction}: far {name.upper()} "
                        f"did not rise with RTS and DTR both high")
                near.set_rts(False)
                for name in ("cts", "ri"):
                    self.assertTrue(wait_for_input(far, name, False))
                self.assertTrue(far.dsr and far.dcd,
                                f"pair {index} {direction}: dropping RTS "
                                f"disturbed DSR/DCD")
                near.set_dtr(False)
                for name in ("dsr", "dcd"):
                    self.assertTrue(wait_for_input(far, name, False))

    def test_receiver_toggling_its_outputs_does_not_corrupt_data(self) -> None:
        # A status update shares the IN path with data, so the receiver's
        # own output changes (which make the sender's inputs change, and
        # the sender's firmware push status headers) must not disturb the
        # stream going the other way.
        pattern = ramp_pattern(4096)
        for index, direction, near, far in self._directions():
            with self.subTest(pair=index, direction=direction):
                configure_pair(near, far, 115200)
                stop = threading.Event()

                def toggle() -> None:
                    level = False
                    while not stop.is_set():
                        level = not level
                        far.set_rts(level)
                        far.set_dtr(level)
                        time.sleep(_TOGGLE_PERIOD)

                t = threading.Thread(target=toggle, daemon=True)
                t.start()
                try:
                    got = tx_one_way(near, far, pattern, timeout=5.0)
                finally:
                    stop.set()
                    t.join()
                far.set_rts(False)
                far.set_dtr(False)
                self.assertEqual(
                    got, pattern,
                    f"pair {index} {direction}: data corrupted while the "
                    f"receiver toggled its own outputs "
                    f"({describe_mismatch(pattern, got)})")


if __name__ == "__main__":
    unittest.main()
