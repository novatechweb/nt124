"""Frame formats on the RS422 bus: 7 and 8 data bits, parity, and 1, 1.5 or 2
stop bits, across slow to fast bauds, with EVERY slave port checked.

Mirrors functional/common/test_frame_formats.py (same formats and bauds, and
the same NT124_FORMAT_BAUDS / _PARITY / _DATABITS variables -- see its
docstring for why these formats matter), with the RS422 receiver rule. For
each format and baud, all 8 ports are set to the format and then:

- the master sends the pattern: every slave must receive it intact, and the
  master nothing;
- each slave in turn sends it: the master must receive it intact, and no
  other port anything.

Each slave is tested on its own, one at a time (two slaves at once would
collide), so a port that fails in one format while the others pass shows up
by number.

The payload is sized to about _TARGET_SECONDS on the wire per transmission
(capped at _MAX_SIZE bytes), shorter than the point-to-point test's
default because there are 8 transmissions per format and baud. Set
NT124_BUS_FORMAT_SECONDS to change it. 7-bit formats use a payload below
0x80, since the eighth bit isn't carried.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_frame_formats.py
"""
import os
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

# Shared with the point-to-point test so both cover the same formats.
from functional.common.test_frame_formats import (  # noqa: E402
    _BAUDS, _FORMATS, _MAX_SIZE, _pattern_for)
from support import RS422BusTestCase  # noqa: E402

_TARGET_SECONDS = float(os.environ.get("NT124_BUS_FORMAT_SECONDS", "2"))
_SETTLE = 0.3


class TestBusFrameFormats(RS422BusTestCase):

    def test_every_port_in_every_frame_format(self) -> None:
        try:
            for fmt in _FORMATS:
                for baud in _BAUDS:
                    size = min(_MAX_SIZE, int(
                        baud * _TARGET_SECONDS // fmt.frame_bits))
                    pattern = _pattern_for(fmt.databits, size)
                    for _, port in self.each_port():
                        port.configure(baud, databits=fmt.databits,
                                       parity=fmt.parity,
                                       stopbits=fmt.stopbits)
                    time.sleep(_SETTLE)

                    desc = (f"@ {baud} {fmt.databits}{fmt.parity.upper()}"
                            f"{fmt.stopbits}")
                    # The master first, then every slave on its own.
                    for sender in [self.master_index] + self.slave_indices:
                        role = ("master" if sender == self.master_index
                                else "slave")
                        with self.subTest(baud=baud, databits=fmt.databits,
                                          parity=fmt.parity,
                                          stopbits=fmt.stopbits,
                                          sender=sender):
                            self.check_bus_round(
                                sender, pattern,
                                f"{role} port {sender} sending {size} bytes "
                                f"{desc}")
        finally:
            # End on 115200 8N1 -- what every other test in this suite uses.
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
