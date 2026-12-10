"""Baud mismatch on the RS422 bus: one slave is deliberately set to a
different baud than the rest of the bus (master included). The expected,
boring outcome is that only that slave's own UART is affected -- not a hang,
and never a false clean match -- and that everything else keeps working while
it lasts and the slave works again as soon as it agrees. Both orientations
are tried, a slave slower than the bus and faster than it, for every slave in
turn. Mirrors functional/common/test_baud_mismatch.py and
functional/fiber/test_ring_baud_mismatch.py.

With slave K mismatched:
- the master sends: K must not decode the pattern correctly (garbled or
  missing is fine) and every other slave must receive it intact, the master
  nothing;
- K sends: the master must not decode the pattern correctly and no slave may
  hear anything;
- another slave sends: the master must receive it intact and nobody else
  anything -- K's mismatch must not disturb it;
- after K is set back to the bus baud, the master and K each get through
  cleanly again.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_baud_mismatch.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, ramp_pattern  # noqa: E402

_SIZE = 256
_PATTERN = ramp_pattern(_SIZE)
# (bus baud, the one slave's baud)
_COMBINATIONS = ((115200, 9600), (9600, 115200))
# A mismatched receiver may get little or nothing, so don't wait long for
# the full payload there.
_GARBAGE_TIMEOUT = 1.0


class TestBusBaudMismatch(RS422BusTestCase):

    def _expect_garbage(self, sender: int, victim: int, label: str) -> None:
        """`sender` sends; `victim` (a receiver) must not decode _PATTERN
        and no port that shouldn't hear anything may; every other expected
        receiver must get it intact."""
        heard = self.bus_round(sender, _PATTERN, timeout=_GARBAGE_TIMEOUT)
        expected = set(self.expected_receivers(sender))
        problems = []
        if heard[victim] == _PATTERN:
            problems.append(f"port {victim} decoded the pattern correctly "
                            f"despite the baud mismatch")
        for i, got in heard.items():
            if i == victim:
                continue
            want = _PATTERN if i in expected else b""
            if got != want:
                problems.append(f"port {i}: expected "
                                f"{'the pattern' if want else 'nothing'}, "
                                f"got {len(got)} bytes")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_mismatched_slave_is_isolated(self) -> None:
        master = self.master_index
        try:
            for bus_baud, slave_baud in _COMBINATIONS:
                for victim in self.slave_indices:
                    other = next(i for i in self.slave_indices if i != victim)
                    with self.subTest(bus_baud=bus_baud, slave_baud=slave_baud,
                                      slave=victim):
                        for _, port in self.each_port():
                            port.configure(bus_baud)
                        self.ports[victim].configure(slave_baud)
                        desc = (f"slave {victim} at {slave_baud} on a "
                                f"{bus_baud} bus")

                        self._expect_garbage(
                            master, victim, f"master sending, {desc}")
                        self._expect_garbage(
                            victim, master, f"slave {victim} sending, {desc}")
                        self.check_bus_round(
                            other, _PATTERN,
                            f"slave {other} sending while {desc}")

                        self.ports[victim].configure(bus_baud)
                        self.check_bus_round(
                            master, _PATTERN,
                            f"master sending after slave {victim} was set "
                            f"back to {bus_baud}")
                        self.check_bus_round(
                            victim, _PATTERN,
                            f"slave {victim} sending after it was set back "
                            f"to {bus_baud}")
        finally:
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
