"""All pairs streaming in both directions at once while every port toggles
its own RTS and DTR. The firmware coalesces modem-status updates for all
four ports of a card on one SysTick, so this is the case where one port's
status traffic could disturb another port's data, which the one-pair
toggling tests cannot show.

Each of the eight flows has its own pattern, so bytes from another flow show
up as foreign data in the mismatch description, not just as a length error.
Each port toggles at a slightly different period so the toggles do not line
up with each other.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS and RI,
DTR -> far DSR and DCD.

Run directly:
    python3 test_concurrent_pairs_with_modem_toggling.py
"""
import contextlib
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from functional.rs232.test_lines_toggled_while_transmitting import _Toggler  # noqa: E402
from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     wait_for_input, write_chunked)

_SIZE = 16384  # about 1.4 s per flow at 115200
_BASE_PERIOD = 0.02
_PERIOD_STEP = 0.003
_MIN_TOGGLES = 10
_FAR_INPUTS = ("cts", "ri", "dsr", "dcd")


def _pattern(flow: int) -> bytes:
    return bytes((i + 32 * flow) % 256 for i in range(_SIZE))


class TestConcurrentPairsWithModemToggling(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    def test_all_pairs_streaming_while_every_port_toggles(self) -> None:
        flows = []  # (label, sender, receiver, pattern)
        ports = []
        for index, a, b in self.each_pair():
            configure_pair(a, b, 115200)
            flows.append((f"pair {index} a->b", a, b, _pattern(2 * index)))
            flows.append((f"pair {index} b->a", b, a, _pattern(2 * index + 1)))
            ports.extend((a, b))

        got: dict[str, bytes] = {}
        errors: list[Exception] = []

        def send(sender, data) -> None:
            try:
                write_chunked(sender, data)
            except Exception as e:  # surfaced below
                errors.append(e)

        def receive(label, receiver) -> None:
            got[label] = receiver.read_until_quiet(max_wait=10.0)

        with contextlib.ExitStack() as stack:
            togglers = [
                stack.enter_context(
                    _Toggler(port, _BASE_PERIOD + _PERIOD_STEP * n))
                for n, port in enumerate(ports)]
            threads = []
            for label, sender, receiver, pattern in flows:
                threads.append(threading.Thread(
                    target=send, args=(sender, pattern)))
                threads.append(threading.Thread(
                    target=receive, args=(label, receiver)))
            for t in threads:
                t.start()
            for t in threads:
                t.join(timeout=30.0)
        if errors:
            raise errors[0]

        self.assertGreaterEqual(
            min(t.count for t in togglers), _MIN_TOGGLES,
            "a port toggled too few times for the transfer to overlap")
        for label, _, _, pattern in flows:
            with self.subTest(flow=label):
                data = got.get(label, b"")
                self.assertEqual(
                    data, pattern,
                    f"{label}: data corrupted while all ports streamed and "
                    f"toggled ({describe_mismatch(pattern, data)})")

        # Every toggler ended with both outputs high, so every input must too.
        for port in ports:
            for name in _FAR_INPUTS:
                with self.subTest(port=port.device_path, input=name):
                    self.assertTrue(
                        wait_for_input(port, name, True, 3.0),
                        f"{port.device_path} {name.upper()} did not end "
                        f"high after the toggling stopped")


if __name__ == "__main__":
    unittest.main()
