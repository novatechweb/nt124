"""Both ends of a link gating each other at once. Each end has flow control
on and streams to the other, so each port's RTS gates the far transmitter.
The two flows are held and released in an interleaved order, which would
expose a lost wake-up or a stuck transmitter that gating in one direction
alone cannot:

1. the first end drops its RTS: the flow into it must halt, and the flow
   into the other end must keep going;
2. the second end drops its RTS too: both flows halt;
3. the first end raises its RTS: its flow resumes, the other stays halted;
4. the second end raises its RTS: both flows finish.

Both streams must then arrive exactly. This is run with each end taking
the "first" role. Only pairs whose two ports both have a hardware CTS pin
can gate in both directions (ports 2 and 3, see
test_rts_cts_flow_control.py).

Each flow's writer stays blocked for as long as its flow is gated, and that
counts against Peer's 2 s write timeout. A flow is gated across two phases
of _SETTLE + _HOLD each (about 1.2 s in all), so the phases are kept short,
both flows are watched in the same window, and the chunks are small.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS.

Run directly:
    python3 test_rts_cts_both_ends.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from functional.rs232.test_rts_cts_flow_control import _has_hardware_cts  # noqa: E402
from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     ramp_pattern)

_BAUD = 115200
_SIZE = 32768  # about 2.8 s per flow on the wire
_GATE_AT = 2048
_SETTLE = 0.3
_HOLD = 0.3
_PROGRESS = 1024  # minimum bytes a running flow must gain per phase
_CHUNK = 512
_STALL = 3.0


class _Flow:
    """One direction of a link: a writer thread on the sender and a reader
    thread on the receiver, both running until stopped."""

    def __init__(self, label: str, sender, receiver, data: bytes) -> None:
        self.label = label
        self.sender = sender
        self.receiver = receiver
        self.data = data
        self.received = bytearray()
        self.written = 0
        self.error: Exception | None = None
        self._stop = threading.Event()
        self._writer = threading.Thread(target=self._write, daemon=True)
        self._reader = threading.Thread(target=self._read, daemon=True)

    def _write(self) -> None:
        try:
            for i in range(0, len(self.data), _CHUNK):
                part = self.data[i:i + _CHUNK]
                self.sender.write(part)
                self.written += len(part)
        except Exception as e:  # surfaced through describe()
            self.error = e

    def _read(self) -> None:
        while not self._stop.is_set():
            self.received.extend(self.receiver.read_available())

    def start(self) -> None:
        self._reader.start()
        self._writer.start()

    def stop(self) -> None:
        self._stop.set()
        self._reader.join(timeout=2.0)
        self._writer.join(timeout=5.0)

    def describe(self) -> str:
        return (f"{self.label}: received {len(self.received)}, sender wrote "
                f"{self.written}, "
                f"{'still writing' if self._writer.is_alive() else 'finished'}"
                f", write error: {self.error}")


class TestRtsCtsBothEnds(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rtscts(False)
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    tearDown = setUp

    def _wait_len(self, flow: _Flow, count: int, what: str) -> None:
        last_growth = time.monotonic()
        seen = len(flow.received)
        while len(flow.received) < count:
            time.sleep(0.01)
            if len(flow.received) != seen:
                seen = len(flow.received)
                last_growth = time.monotonic()
            elif time.monotonic() - last_growth > _STALL:
                self.fail(f"stream stalled {what}; {flow.describe()}")

    def _phase(self, name: str, halted: list[_Flow],
               running: list[_Flow]) -> None:
        """Watch both flows over the same window: after _SETTLE the halted
        ones must not gain a byte for _HOLD, and the running ones must have
        gained at least _PROGRESS over the whole window. One window per
        phase keeps each gated flow's writer blocked for as short a time as
        possible (see the module docstring)."""
        start = {flow: len(flow.received) for flow in running}
        time.sleep(_SETTLE)
        held_at = {flow: len(flow.received) for flow in halted}
        time.sleep(_HOLD)
        for flow in halted:
            gained = len(flow.received) - held_at[flow]
            self.assertEqual(
                gained, 0,
                f"{name}: {gained} byte(s) arrived on {flow.label} while "
                f"its CTS was low; {flow.describe()}")
        for flow in running:
            gained = len(flow.received) - start[flow]
            self.assertGreaterEqual(
                gained, _PROGRESS,
                f"{name}: {flow.label} gained only {gained} byte(s) "
                f"although its CTS was high; {flow.describe()}")

    def test_interleaved_gating_in_both_directions(self) -> None:
        pairs = [(index, a, b) for index, a, b in self.each_pair()
                 if _has_hardware_cts(a) and _has_hardware_cts(b)]
        if not pairs:
            self.skipTest("no pair has a hardware CTS pin at both ends")
        forward = ramp_pattern(_SIZE)
        backward = bytes(reversed(forward))

        for index, a, b in pairs:
            for first, second in ((a, b), (b, a)):
                with self.subTest(pair=index, first=first.device_path):
                    configure_pair(a, b, _BAUD)
                    a.set_rtscts(True)
                    b.set_rtscts(True)
                    a.flush_input()
                    b.flush_input()
                    flows = {
                        a: _Flow(f"pair {index} b->a", b, a, backward),
                        b: _Flow(f"pair {index} a->b", a, b, forward),
                    }
                    # flows[x] is the flow into x, gated by x's RTS.
                    into_first, into_second = flows[first], flows[second]
                    try:
                        for flow in flows.values():
                            flow.start()
                        for flow in flows.values():
                            self._wait_len(flow, _GATE_AT,
                                           "before any gating")

                        first.set_rts(False)
                        self._phase("first end low",
                                    halted=[into_first], running=[into_second])

                        second.set_rts(False)
                        self._phase("both low",
                                    halted=[into_first, into_second],
                                    running=[])

                        first.set_rts(True)
                        self._phase("first end raised",
                                    halted=[into_second], running=[into_first])

                        second.set_rts(True)
                        for flow in flows.values():
                            self._wait_len(flow, _SIZE, "after both raised")
                        time.sleep(0.5)  # let any excess data show up
                    finally:
                        first.set_rts(True)
                        second.set_rts(True)
                        for flow in flows.values():
                            flow.stop()
                        a.set_rtscts(False)
                        b.set_rtscts(False)
                    for flow in flows.values():
                        if flow.error:
                            raise flow.error
                        data = bytes(flow.received)
                        expected = flow.data
                        self.assertEqual(
                            data, expected,
                            f"{flow.label}: stream corrupted by gating in "
                            f"both directions "
                            f"({describe_mismatch(expected, data)})")


if __name__ == "__main__":
    unittest.main()
