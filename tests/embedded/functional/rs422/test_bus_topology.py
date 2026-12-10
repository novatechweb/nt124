"""RS422 4-wire bus wiring check: for every possible sender, confirms exactly
the right ports receive the message.

- The master (the LAST port in wiring/ring.toml) reaches every slave, and
  does not hear itself: its RX is a separate pair, so there is no loop-back.
- A slave reaches only the master. No other slave hears it.

This is the check for whether the harness is wired the way the other tests
assume: master TX pair to every slave's RX, the slaves' TX pairs joined and
going to the master's RX, and wiring/ring.toml listing the master last. Run
it first on any freshly wired fixture, before trusting any other RS422 bus
test.

Each sender writes a distinct 16-byte pattern (0x10 + its index repeated),
so a failure says where the stray bytes came from, which is usually enough
to find the miswired port. Every port is checked after every send, so a
missing receiver, an extra listener and stray bytes all show up in the same
failure message.

Requires wiring/ring.toml, physically patched for the RS422 4-wire bus with
the transceivers in RS422 mode -- see RS422BusTestCase's docstring in
support.py for the full topology rule.

Run directly:
    python3 test_bus_topology.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase  # noqa: E402

_PATTERN_SIZE = 16
_BASE = 0x10
# After the sender's drain(): long enough for anything leaking onto a wrong
# port to arrive, well past the RX idle flush and USB latency.
_SETTLE = 0.3


def _pattern_for(index: int) -> bytes:
    return bytes([_BASE + index]) * _PATTERN_SIZE


def _describe(data: bytes, port_count: int) -> str:
    if not data:
        return "nothing"
    if len(set(data)) == 1 and _BASE <= data[0] < _BASE + port_count:
        return f"{len(data)} bytes that look like port {data[0] - _BASE}'s pattern"
    return f"{len(data)} bytes ({data[:16].hex(' ')})"


class TestBusTopology(RS422BusTestCase):

    def _check_sender(self, sender_index: int) -> None:
        count = len(self.ports)
        pattern = _pattern_for(sender_index)
        expected = set(self.expected_receivers(sender_index))

        self.clear_all()
        self.speak(sender_index, pattern)
        time.sleep(_SETTLE)
        # timeout=0: take whatever has arrived on each port, however much.
        heard = {i: self.take(i, 1 << 16, timeout=0.0) for i in range(count)}

        problems = []
        for i in range(count):
            want = pattern if i in expected else b""
            if heard[i] == want:
                continue
            role = "master" if i == self.master_index else "slave"
            problems.append(
                f"port {i} ({role}): expected "
                f"{'the pattern' if want else 'nothing'}, got "
                f"{_describe(heard[i], count)}")
        if problems:
            who = "master" if sender_index == self.master_index else "slave"
            self.fail(f"port {sender_index} ({who}) sent "
                      f"{len(pattern)} bytes; " + "; ".join(problems))

    def _configure_all(self) -> None:
        for _, port in self.each_port():
            port.configure(115200)

    def test_master_reaches_every_slave_and_not_itself(self) -> None:
        self._configure_all()
        self._check_sender(self.master_index)

    def test_each_slave_reaches_only_the_master(self) -> None:
        self._configure_all()
        for index in self.slave_indices:
            with self.subTest(sender=index):
                self._check_sender(index)


if __name__ == "__main__":
    unittest.main()
