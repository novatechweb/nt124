"""BREAK requested on an RS422 bus port, between a prefix and a suffix:
checks that the data around it arrives intact, that nothing locks up, and
that every port that shouldn't hear anything heard nothing. Mirrors
rs485/test_break.py with the RS422 receiver rule.

WHAT THIS DOES NOT CHECK: that a break reaches the bus. A logic-analyzer
capture on a slave showed it doesn't. The firmware's break is one break
character (usbuart_send_break() just sets USART_CR1_SBK; the duration passed
to send_break() is ignored), and it never raises the `dir` pin, so on RS422
4-wire the transceiver stays disabled and nothing goes out on the pair. The
receivers therefore see prefix + suffix with no break between them. Seeing
the wire takes a logic analyzer.

Where a break does reach a receiver it arrives as one 0x00 byte (see
functional/rs232/test_break_received.py and
known_issues/received-break-not-distinguished-from-framing-error.md). That
hasn't been measured on this bus, so whether this test would notice a break
that did propagate is unverified.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_break.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, describe_mismatch, write_chunked  # noqa: E402

_PREFIX = bytes(range(16))
_SUFFIX = bytes(range(16, 32))
_BREAK_DURATION = 0.25
_SETTLE = 0.3


class TestBusBreak(RS422BusTestCase):

    def test_break_reaches_only_the_right_ports(self) -> None:
        for _, port in self.each_port():
            port.configure(115200)
        expected_data = _PREFIX + _SUFFIX

        for sender in [self.master_index] + self.slave_indices:
            role = "master" if sender == self.master_index else "slave"
            with self.subTest(sender=sender):
                self.clear_all()
                port = self.ports[sender]
                write_chunked(port, _PREFIX)
                port.drain()
                port.send_break(_BREAK_DURATION)
                write_chunked(port, _SUFFIX)
                port.drain()

                expected = set(self.expected_receivers(sender))
                heard = {i: b"" for i in range(len(self.ports))}
                for i in expected:
                    heard[i] = self.take(i, len(expected_data), timeout=3.0)
                time.sleep(_SETTLE)
                for i in heard:
                    heard[i] += self.take(i, 1 << 16, timeout=0.0)

                problems = []
                for i, got in heard.items():
                    want = expected_data if i in expected else b""
                    if got != want:
                        problems.append(
                            f"port {i}: "
                            + (describe_mismatch(want, got) if want else
                               f"expected nothing, got {len(got)} bytes "
                               f"({got[:16].hex(' ')})"))
                if problems:
                    self.fail(f"{role} port {sender} break: "
                              + "; ".join(problems))


if __name__ == "__main__":
    unittest.main()
