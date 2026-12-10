"""RTS/CTS gating while a transfer is already running. The far end drops its
RTS partway through a long stream: on a port with a hardware CTS pin
(ports 2 and 3, see test_rts_cts_flow_control.py) the data must stop
arriving, and once RTS is raised again the rest must follow with nothing
lost, duplicated or reordered. That is the case the held-before-start test
cannot reach: the USART may be mid-frame and a DMA buffer already queued
when CTS falls.

Ports 0 and 1 have no CTS pin, so there the same mid-stream drop must not
slow the stream: the whole pattern has to arrive while RTS stays low.

A second test chatters the far RTS every 10 ms and every 50 ms for the
whole stream, so CTS edges land at arbitrary points in a character and in a
DMA hand-off. Every byte must still arrive exactly once and in order.

The gate is dropped three times at different offsets in the stream. After
each drop, bytes already in flight are allowed _SETTLE seconds to land,
then nothing may arrive for _HOLD seconds.

The sender writes in small chunks. A write() that blocks while the gate is
closed counts that time against Peer's 2 s write timeout, so with the usual
half-second chunks one call spans all three gates and raises, cutting the
stream short for a reason that has nothing to do with the firmware. A chunk
this small can only ever be blocked across a single gate.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS.

Run directly:
    python3 test_rts_cts_mid_stream.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     ramp_pattern, wait_for_input)
from functional.rs232.test_rts_cts_flow_control import _has_hardware_cts  # noqa: E402

_BAUD = 115200
_SIZE = 16384  # about 1.4 s on the wire
_GATE_AT = (2048, 6144, 10240)  # bytes received when RTS is dropped
_SETTLE = 0.3
_HOLD = 0.7
_STALL = 3.0  # how long to wait for data that should arrive
_CHUNK = 512  # about 44 ms of line time at 115200
_CHATTER_PERIODS = (0.01, 0.05)
_MIN_CHATTER = 50  # toggles, so the stream really overlapped with them


class _RtsChatter:
    """Toggles a port's RTS until stopped, then leaves it high."""

    def __init__(self, port, period: float) -> None:
        self._port = port
        self._period = period
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.count = 0

    def _run(self) -> None:
        level = False
        while not self._stop.is_set():
            self._port.set_rts(level)
            level = not level
            self.count += 1
            time.sleep(self._period)

    def __enter__(self) -> "_RtsChatter":
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        self._thread.join()
        self._port.set_rts(True)


class TestRtsCtsMidStream(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rtscts(False)
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    tearDown = setUp

    def _directions(self, hardware_cts: bool):
        for index, a, b in self.each_pair():
            for direction, sender, receiver in (("a->b", a, b),
                                                ("b->a", b, a)):
                if _has_hardware_cts(sender) == hardware_cts:
                    yield index, direction, sender, receiver

    @staticmethod
    def _collect(receiver, into: bytearray, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            into.extend(receiver.read_available())

    def _collect_until(self, receiver, into: bytearray, count: int,
                       what: str) -> None:
        """Read until `into` holds `count` bytes, failing if the stream
        stalls for _STALL seconds first."""
        last_growth = time.monotonic()
        seen = len(into)
        while len(into) < count:
            into.extend(receiver.read_available())
            if len(into) != seen:
                seen = len(into)
                last_growth = time.monotonic()
            elif time.monotonic() - last_growth > _STALL:
                self.fail(f"stream stalled at {len(into)} of {count} bytes "
                          f"{what}; {self._writer_state()}")

    def _writer_state(self) -> str:
        """Where the sender's writer thread is, so a stalled stream can be
        told apart from a writer that died or never finished queuing."""
        return (f"sender wrote {self._written[0]} bytes, "
                f"{'still writing' if self._writer.is_alive() else 'finished'}"
                f", write error: {self._errors[0] if self._errors else None}")

    def _start_sender(self, sender, pattern: bytes):
        errors: list[Exception] = []
        written = [0]

        def run() -> None:
            try:
                for i in range(0, len(pattern), _CHUNK):
                    part = pattern[i:i + _CHUNK]
                    sender.write(part)
                    written[0] += len(part)
            except Exception as e:  # surfaced by the caller
                errors.append(e)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self._writer, self._errors, self._written = thread, errors, written
        return thread, errors

    def test_stream_stops_on_cts_low_and_resumes_without_loss(self) -> None:
        pattern = ramp_pattern(_SIZE)
        for index, direction, sender, receiver in self._directions(True):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, _BAUD)
                sender.set_rtscts(True)
                receiver.flush_input()
                received = bytearray()
                thread, errors = self._start_sender(sender, pattern)
                try:
                    for gate_at in _GATE_AT:
                        self._collect_until(receiver, received, gate_at,
                                            "before the gate dropped")
                        receiver.set_rts(False)
                        self._collect(receiver, received, _SETTLE)
                        held_at = len(received)
                        self._collect(receiver, received, _HOLD)
                        self.assertEqual(
                            len(received), held_at,
                            f"pair {index} {direction}: "
                            f"{len(received) - held_at} byte(s) arrived "
                            f"while CTS was low (gate dropped at about "
                            f"{gate_at}; sender CTS={sender.cts})")
                        receiver.set_rts(True)
                    self._collect_until(receiver, received, _SIZE,
                                        "after the gate reopened")
                    thread.join(timeout=5.0)
                finally:
                    receiver.set_rts(True)
                    sender.set_rtscts(False)
                if errors:
                    raise errors[0]
                # A short read would already have failed above, so any
                # excess is extra, duplicated data.
                received.extend(receiver.read_until_quiet(quiet=0.5,
                                                          max_wait=1.5))
                self.assertEqual(
                    bytes(received), pattern,
                    f"pair {index} {direction}: stream corrupted across "
                    f"{len(_GATE_AT)} CTS gates "
                    f"({describe_mismatch(pattern, bytes(received))})")

    def test_enabling_flow_control_halts_and_disabling_releases(self) -> None:
        # CTS is already low and flow control off, so the stream runs.
        # Turning flow control on mid-stream must stop it, and turning it
        # off again must let the rest through with nothing lost.
        pattern = ramp_pattern(_SIZE)
        for index, direction, sender, receiver in self._directions(True):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, _BAUD)
                receiver.set_rts(False)
                self.assertTrue(
                    wait_for_input(sender, "cts", False),
                    f"pair {index} {direction}: sender CTS did not fall")
                receiver.flush_input()
                received = bytearray()
                thread, errors = self._start_sender(sender, pattern)
                try:
                    self._collect_until(receiver, received, _GATE_AT[0],
                                        "with flow control off and CTS low")
                    sender.set_rtscts(True)
                    self._collect(receiver, received, _SETTLE)
                    held_at = len(received)
                    self._collect(receiver, received, _HOLD)
                    self.assertEqual(
                        len(received), held_at,
                        f"pair {index} {direction}: "
                        f"{len(received) - held_at} byte(s) arrived after "
                        f"flow control was turned on with CTS low")
                    sender.set_rtscts(False)
                    self._collect_until(receiver, received, _SIZE,
                                        "after flow control was turned off")
                    thread.join(timeout=5.0)
                finally:
                    receiver.set_rts(True)
                    sender.set_rtscts(False)
                if errors:
                    raise errors[0]
                received.extend(receiver.read_until_quiet(quiet=0.5,
                                                          max_wait=1.5))
                self.assertEqual(
                    bytes(received), pattern,
                    f"pair {index} {direction}: stream corrupted by turning "
                    f"flow control on and off mid-stream "
                    f"({describe_mismatch(pattern, bytes(received))})")

    def test_cts_chatter_does_not_lose_or_repeat_bytes(self) -> None:
        pattern = ramp_pattern(_SIZE)
        for period in _CHATTER_PERIODS:
            for index, direction, sender, receiver in self._directions(True):
                with self.subTest(period=period, pair=index,
                                  direction=direction):
                    configure_pair(sender, receiver, _BAUD)
                    sender.set_rtscts(True)
                    receiver.flush_input()
                    received = bytearray()
                    thread, errors = self._start_sender(sender, pattern)
                    chatter = _RtsChatter(receiver, period)
                    try:
                        with chatter:
                            self._collect_until(receiver, received, _SIZE,
                                                "during CTS chatter")
                            thread.join(timeout=5.0)
                    finally:
                        receiver.set_rts(True)
                        sender.set_rtscts(False)
                    if errors:
                        raise errors[0]
                    received.extend(receiver.read_until_quiet(quiet=0.5,
                                                              max_wait=1.5))
                    self.assertGreaterEqual(
                        chatter.count, _MIN_CHATTER,
                        f"pair {index} {direction}: only {chatter.count} "
                        f"RTS toggles, so the stream was not really "
                        f"overlapped with them")
                    self.assertEqual(
                        bytes(received), pattern,
                        f"pair {index} {direction} @ {period} s chatter: "
                        f"stream corrupted "
                        f"({describe_mismatch(pattern, bytes(received))})")
                    for name in ("cts", "ri"):
                        self.assertTrue(
                            wait_for_input(sender, name, True, 3.0),
                            f"pair {index} {direction}: sender "
                            f"{name.upper()} did not end high after the "
                            f"chatter stopped")

    def test_ports_without_hardware_cts_keep_streaming(self) -> None:
        pattern = ramp_pattern(_SIZE)
        for index, direction, sender, receiver in self._directions(False):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, _BAUD)
                sender.set_rtscts(True)
                receiver.flush_input()
                received = bytearray()
                thread, errors = self._start_sender(sender, pattern)
                try:
                    self._collect_until(receiver, received, _GATE_AT[0],
                                        "before the gate dropped")
                    receiver.set_rts(False)  # and left low to the end
                    self._collect_until(receiver, received, _SIZE,
                                        "with the far RTS low (this port "
                                        "has no CTS pin and must not gate)")
                    thread.join(timeout=5.0)
                finally:
                    receiver.set_rts(True)
                    sender.set_rtscts(False)
                if errors:
                    raise errors[0]
                received.extend(receiver.read_until_quiet(quiet=0.5,
                                                          max_wait=1.5))
                self.assertEqual(
                    bytes(received), pattern,
                    f"pair {index} {direction}: {sender.device_path} has no "
                    f"hardware CTS but its stream was disturbed when the "
                    f"far RTS dropped "
                    f"({describe_mismatch(pattern, bytes(received))})")


if __name__ == "__main__":
    unittest.main()
