"""How long after the last byte leaves the wire a short write reaches the host.

The firmware holds a partial RX packet until an idle timer expires (a few
frame times with no new character, tim_table[] in uart.c), then flushes it.
Every other test checks that the data arrives, with timeouts of seconds, so
none would notice that flush moving from 3 ms to 30 ms, or from 25 ms to
8 ms. This one measures it.

For each case one pair at a time sends a short write and the far side reads
it. latency = (far side has all bytes) - (write started) - (time the bytes
need on the wire), so it is the flush delay plus USB and driver overhead.
The median of several repeats is used, to ride out host scheduling noise.

- Upper bound, every case: the median must not exceed the designed idle
  timeout plus _LATE_SLACK. This is the user-visible requirement.
- Lower bound, every case: the median must not be under the designed idle
  timeout minus _EARLY_SLACK. Measured overhead on top of the design is
  0 to 1.3 ms with under 1 ms spread, so this catches a timer that is a
  frame short or long at the slow bauds, and picking the wrong tim_table[]
  column for a frame format. A flush that is too early is harmless on its
  own, so this is a regression check on the table, not a behaviour
  requirement. At 115200 baud the floor is 0, so only the upper bound
  applies there.

The formats cover the three tim_table[] columns (10, 11 and 12 bit frames),
including those whose length is not what the data-bits value suggests:
parity takes a bit of the USART word, so 7E1 is 10 bits and 8E2 is 12.

Sizes: 1 byte, 28 (one short of a full 29-byte RX buffer, so only the timer
can flush it), 30 (one full buffer, then one leftover byte for the timer).

The measured values are printed for every case, so the bounds can be
checked against real numbers on this rig.

Run directly:
    python3 test_rx_idle_flush_latency.py
"""
import statistics
import sys
import time
import unittest
from pathlib import Path
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import PairTestCase, configure_pair  # noqa: E402


class _Case(NamedTuple):
    baud: int
    databits: int
    parity: str
    stopbits: float
    wire_bits: float  # bits per frame on the wire, including the start bit
    timer_bits: int  # frame length the firmware uses (1.5 stop bits count as 2)


_CASES = (
    _Case(1200, 8, "n", 1.0, 10, 10),
    _Case(2400, 8, "n", 1.0, 10, 10),
    _Case(9600, 8, "n", 1.0, 10, 10),
    _Case(115200, 8, "n", 1.0, 10, 10),
    _Case(1200, 8, "e", 2.0, 12, 12),
    # 1.5 stop bits go out as 2 (measured: 28 and 30 byte writes take 0.5 bit per byte longer than 11.5)
    _Case(1200, 8, "o", 1.5, 12, 12),
    _Case(1200, 7, "e", 1.0, 10, 10),
    _Case(1200, 7, "o", 1.0, 10, 10),
    _Case(1200, 7, "e", 2.0, 11, 11),
)
_SIZES = (1, 28, 30)
_REPEATS = 5
# Allowed either side of the designed idle timeout. Measured on this rig the
# flush lands 0 to 1.3 ms after the design with under 1 ms spread (USB, driver
# and scheduling), so these leave room without hiding a one-frame error.
_LATE_SLACK = 0.005
_EARLY_SLACK = 0.001


def _idle_frames(baud: int) -> int:
    """Idle timeout in frames, as designed in tim_table[] (uart.c)."""
    if baud <= 57600:
        return 3
    return 6 if baud == 115200 else 12


class TestRxIdleFlushLatency(PairTestCase):

    def test_partial_packet_is_flushed_after_the_idle_timeout(self) -> None:
        pairs = list(self.each_pair())
        try:
            for case in _CASES:
                frame_time = case.wire_bits / case.baud
                designed = (_idle_frames(case.baud) * case.timer_bits
                            / case.baud)
                for index, near, far in pairs:
                    configure_pair(near, far, case.baud,
                                   databits=case.databits,
                                   parity=case.parity,
                                   stopbits=case.stopbits)
                    for size in _SIZES:
                        data = bytes(range(1, size + 1))
                        wire = size * frame_time
                        samples = []
                        for _ in range(_REPEATS):
                            far.flush_input()
                            start = time.monotonic()
                            near.write(data)
                            received = far.read_payload(size, timeout=2.0)
                            elapsed = time.monotonic() - start
                            self.assertEqual(
                                received, data,
                                f"pair {index} @ {case.baud}: {size} bytes "
                                f"came back as {received!r}")
                            samples.append(elapsed - wire)
                            near.drain()

                        median = statistics.median(samples)
                        print(f"  pair {index} @ {case.baud} "
                              f"{case.databits}{case.parity.upper()}"
                              f"{case.stopbits} {size:>2} bytes: median "
                              f"{median * 1000:6.1f} ms after the wire "
                              f"(min {min(samples) * 1000:.1f}, max "
                              f"{max(samples) * 1000:.1f}), designed idle "
                              f"{designed * 1000:.1f} ms")
                        with self.subTest(pair=index, baud=case.baud,
                                          parity=case.parity,
                                          stopbits=case.stopbits, size=size):
                            self.assertLessEqual(
                                median, designed + _LATE_SLACK,
                                f"pair {index} @ {case.baud}: {size} bytes "
                                f"arrived {median * 1000:.1f} ms after the "
                                f"wire, more than the {designed * 1000:.1f} "
                                f"ms idle timeout plus "
                                f"{_LATE_SLACK * 1000:.0f} ms slack")
                            floor = max(0.0, designed - _EARLY_SLACK)
                            self.assertGreaterEqual(
                                median, floor,
                                f"pair {index} @ {case.baud}: {size} bytes "
                                f"arrived {median * 1000:.1f} ms after the "
                                f"wire, under the {designed * 1000:.1f} ms "
                                f"idle timeout minus "
                                f"{_EARLY_SLACK * 1000:.0f} ms -- the idle "
                                f"timer looks too short, or the wrong "
                                f"tim_table[] column was picked")
        finally:
            for _, near, far in pairs:
                near.configure(115200)
                far.configure(115200)


if __name__ == "__main__":
    unittest.main()
