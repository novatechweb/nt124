"""Long continuous streams at slow bauds on the RS422 bus, from every port.

Every other bulk test here runs at 115200. The slow bauds are where a frame
is on the wire longest, so any logic that decides "the transmitter is done"
from a timer rather than the hardware (the `dir` pin release,
tx_empty_delay[] in uart.c) has the most room to be wrong -- it only shows
up as data cut off mid-stream when packets keep arriving just in time (fixed
in firmware commit 6eb01e9). On this bus each slave's `dir` pin gates its
driver onto the shared slave pair, so a premature release truncates the
stream at the master. See functional/common/test_slow_baud_stream.py, which
this mirrors, for the point-to-point version.

The master streams to every slave, then each slave streams to the master in
turn. The payload is a non-repeating ramp (support.ramp_pattern), so a lost,
duplicated or shifted byte shows up as a jump at a specific offset. Every
port that shouldn't hear the stream must hear nothing. Each stream takes
about 10 s on the wire, capped at 4096 bytes, so the whole run is several
minutes.

The test shares the point-to-point test's knobs, e.g. NT124_STREAM_BAUDS=4800
limits a run to one baud for a short logic-analyzer capture, and
NT124_RAMP_START shifts the ramp to tell a corruption at a fixed offset from
one that follows a particular byte value.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_slow_baud_stream.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

# Shared with the point-to-point test so both read the same environment.
from functional.common.test_slow_baud_stream import (  # noqa: E402
    _BAUDS, _RAMP_START, _size_for)
from support import RS422BusTestCase, ramp_pattern  # noqa: E402


class TestBusSlowBaudStream(RS422BusTestCase):

    def test_every_sender_streams_cleanly(self) -> None:
        try:
            for baud in _BAUDS:
                size = _size_for(baud)
                pattern = ramp_pattern(size + _RAMP_START)[_RAMP_START:]
                for _, port in self.each_port():
                    port.configure(baud)
                for sender in [self.master_index] + self.slave_indices:
                    role = "master" if sender == self.master_index else "slave"
                    with self.subTest(baud=baud, sender=sender):
                        self.check_bus_round(
                            sender, pattern,
                            f"{role} port {sender} streaming {size} bytes "
                            f"@ {baud}", timeout=5.0)
        finally:
            # End on 115200 -- the baud every other test in this suite uses.
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
