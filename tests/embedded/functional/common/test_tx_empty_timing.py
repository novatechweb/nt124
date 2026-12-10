"""How long `drain()` (tcdrain) takes to return after a write, per baud.

The nt124 kernel driver backs tcdrain() with the firmware's TX-empty
notification (GET_TXEMPTY / the TXEMPTY status bit), which the firmware
sends tx_empty_delay[baud] milliseconds after its TX DMA finishes
(uart.c). That delay is the only host-visible effect of the table, so it's
checked from the outside here:

- never too early: drain() must not return before the bytes could have
  physically left the port, i.e. before len*10/baud seconds (a little
  slack for timer granularity). A premature TXEMPTY would let a caller
  believe the data was sent, or release a half-duplex line, while a frame
  was still on the wire.
- not much too late: drain() must not take much longer than that either.
  The overhead (USB, driver polling, tx_empty_delay[]) is printed for each
  baud so a change to the table can be compared against it.

Standard termios bauds only -- 14400 and 28800 are in tx_empty_delay[] but
can't be requested through pyserial.

Run directly:
    python3 test_tx_empty_timing.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, describe_mismatch, drain, ramp_pattern  # noqa: E402

_BAUDS = (1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400)
_TARGET_SECONDS = 0.5
_MAX_SIZE = 2048
_BITS_PER_FRAME = 10  # 8N1

# drain() returning this much *before* the wire time is a failure; a little
# is tolerated for timer granularity.
_EARLY_SLACK = 0.005
# drain() returning this much *after* the wire time is a failure. Generous:
# it has to cover USB scheduling, the driver's polling interval and
# tx_empty_delay[] (at most ~20 ms), and is here to catch a hang or a
# runaway delay, not to be a tight bound.
_LATE_SLACK = 0.25


def _size_for(baud: int) -> int:
    return max(16, min(_MAX_SIZE,
                       int(baud * _TARGET_SECONDS / _BITS_PER_FRAME)))


class TestTxEmptyTiming(PairTestCase):

    def test_drain_waits_for_the_wire(self) -> None:
        try:
            for baud in _BAUDS:
                size = _size_for(baud)
                pattern = ramp_pattern(size)
                wire_time = size * _BITS_PER_FRAME / baud
                for index, near, far in self.each_pair():
                    with self.subTest(baud=baud, pair=index):
                        near.configure(baud)
                        far.configure(baud)
                        drain(far)

                        start = time.monotonic()
                        near.write(pattern)
                        near.drain()
                        elapsed = time.monotonic() - start

                        print(f"  pair {index} @ {baud}: {size} bytes, wire "
                              f"{wire_time * 1000:.1f} ms, drain() took "
                              f"{elapsed * 1000:.1f} ms "
                              f"(+{(elapsed - wire_time) * 1000:.1f} ms)")

                        self.assertGreaterEqual(
                            elapsed, wire_time - _EARLY_SLACK,
                            f"pair {index} @ {baud}: drain() returned after "
                            f"{elapsed * 1000:.1f} ms, before the "
                            f"{wire_time * 1000:.1f} ms the bytes need on "
                            f"the wire -- TX-empty reported too early")
                        self.assertLessEqual(
                            elapsed, wire_time + _LATE_SLACK,
                            f"pair {index} @ {baud}: drain() took "
                            f"{elapsed * 1000:.1f} ms for a "
                            f"{wire_time * 1000:.1f} ms transfer")

                        received = far.read_payload(size, timeout=2.0)
                        self.assertEqual(
                            received, pattern,
                            f"pair {index} @ {baud}: data wrong after "
                            f"drain() ({describe_mismatch(pattern, received)})")
        finally:
            for _, near, far in self.each_pair():
                near.configure(115200)
                far.configure(115200)

    def test_drain_on_idle_port_returns_quickly(self) -> None:
        for index, near, far in self.each_pair():
            with self.subTest(pair=index):
                # Both ends at 9600, or far (still at 115200) misreads the
                # byte and the garbage leaks into the next test's data.
                near.configure(9600)
                far.configure(9600)
                drain(far)
                near.write(b"\x00")
                near.drain()  # let that byte finish first

                start = time.monotonic()
                near.drain()
                elapsed = time.monotonic() - start
                drain(far)
                near.configure(115200)
                far.configure(115200)
                drain(far)
                self.assertLess(
                    elapsed, 0.25,
                    f"pair {index}: drain() on an idle port took "
                    f"{elapsed * 1000:.1f} ms")


if __name__ == "__main__":
    unittest.main()
