"""A port toggling its own RTS and DTR while it transmits must not corrupt
or lose data at the far end. Each change makes the far firmware push a
modem-status update on the same IN endpoint that carries the incoming data,
so status packets and data are interleaved for the whole transfer.

test_modem_line_events.py covers the opposite case, the receiver toggling
its outputs while the sender transmits. Here the transmitter toggles, and a
second test has both ends transmitting and toggling at once.

Run directly:
    python3 test_lines_toggled_while_transmitting.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     ramp_pattern, tx_one_way, wait_for_input, write_chunked)

# About 1.4 s of data in every case, so the toggling overlaps the transfer.
_CASES = ((115200, 16384), (9600, 1024))
_TOGGLE_PERIOD = 0.02
_MIN_TOGGLES = 10
_FAR_INPUTS = ("cts", "ri", "dsr", "dcd")


class _Toggler:
    """Toggles a port's RTS and DTR together until stopped."""

    def __init__(self, port, period: float = _TOGGLE_PERIOD) -> None:
        self._port = port
        self._period = period
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.count = 0

    def _run(self) -> None:
        level = False
        while not self._stop.is_set():
            level = not level
            self._port.set_rts(level)
            self._port.set_dtr(level)
            self.count += 1
            time.sleep(self._period)

    def __enter__(self) -> "_Toggler":
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self._stop.set()
        self._thread.join()
        self._port.set_rts(True)
        self._port.set_dtr(True)


class TestLinesToggledWhileTransmitting(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    def _directions(self):
        for index, a, b in self.each_pair():
            yield index, "a->b", a, b
            yield index, "b->a", b, a

    def _assert_far_inputs_high(self, index, direction, far) -> None:
        for name in _FAR_INPUTS:
            self.assertTrue(
                wait_for_input(far, name, True, 3.0),
                f"pair {index} {direction}: far {name.upper()} did not end "
                f"high after the toggling stopped")

    def test_transmitter_toggling_its_outputs_does_not_corrupt_data(self) -> None:
        for baud, size in _CASES:
            pattern = ramp_pattern(size)
            for index, direction, near, far in self._directions():
                with self.subTest(baud=baud, pair=index, direction=direction):
                    configure_pair(near, far, baud)
                    with _Toggler(near) as toggler:
                        got = tx_one_way(near, far, pattern, timeout=5.0)
                    self.assertGreaterEqual(
                        toggler.count, _MIN_TOGGLES,
                        f"pair {index} {direction} @ {baud}: only "
                        f"{toggler.count} toggles, so the transfer was not "
                        f"really overlapped with them")
                    self.assertEqual(
                        got, pattern,
                        f"pair {index} {direction} @ {baud}: data corrupted "
                        f"while the transmitter toggled its own outputs "
                        f"({describe_mismatch(pattern, got)})")
                    self._assert_far_inputs_high(index, direction, far)

    def test_both_ends_transmitting_and_toggling(self) -> None:
        pattern_ab = ramp_pattern(16384)
        pattern_ba = bytes(reversed(pattern_ab))
        for index, a, b in self.each_pair():
            with self.subTest(pair=index):
                configure_pair(a, b, 115200)
                a.flush_input()
                b.flush_input()
                got: dict[str, bytes] = {}
                errors: list[Exception] = []

                def send(port, data) -> None:
                    try:
                        write_chunked(port, data)
                    except Exception as e:  # surfaced below
                        errors.append(e)

                def read(name, port) -> None:
                    got[name] = port.read_until_quiet(max_wait=8.0)

                with _Toggler(a) as ta, _Toggler(b) as tb:
                    threads = [
                        threading.Thread(target=send, args=(a, pattern_ab)),
                        threading.Thread(target=send, args=(b, pattern_ba)),
                        threading.Thread(target=read, args=("a", a)),
                        threading.Thread(target=read, args=("b", b)),
                    ]
                    for t in threads:
                        t.start()
                    for t in threads:
                        t.join(timeout=20.0)
                if errors:
                    raise errors[0]
                self.assertGreaterEqual(min(ta.count, tb.count),
                                        _MIN_TOGGLES)
                self.assertEqual(
                    got.get("b"), pattern_ab,
                    f"pair {index} a->b corrupted with both ends busy "
                    f"({describe_mismatch(pattern_ab, got.get('b', b''))})")
                self.assertEqual(
                    got.get("a"), pattern_ba,
                    f"pair {index} b->a corrupted with both ends busy "
                    f"({describe_mismatch(pattern_ba, got.get('a', b''))})")


if __name__ == "__main__":
    unittest.main()
