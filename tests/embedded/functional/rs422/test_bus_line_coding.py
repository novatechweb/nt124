"""Line-coding sweep on the RS422 bus: change baud, parity or stop bits on
every port and confirm each sender (the master, then every slave on its own)
still gets through cleanly at each setting, with nothing heard by a port
that shouldn't hear it. Mirrors rs485/test_line_coding.py with the RS422
receiver rule. test_bus_frame_formats.py covers the data-bits/parity/stop
combinations up to 115200; this adds 230400 and changes one setting at a
time.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_line_coding.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase  # noqa: E402

_PATTERN = bytes(range(16))


class TestBusLineCoding(RS422BusTestCase):

    def _check(self, label: str) -> None:
        for sender in [self.master_index] + self.slave_indices:
            role = "master" if sender == self.master_index else "slave"
            with self.subTest(setting=label, sender=sender):
                self.check_bus_round(sender, _PATTERN,
                                     f"{label}: {role} port {sender} sending")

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
