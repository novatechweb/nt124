"""What happens to data held behind a low CTS when the port is closed or its
baud rate changes (ports 2 and 3, which have a hardware CTS pin, see
test_rts_cts_flow_control.py). Both behaviours below were first measured on
hardware, then pinned here:

- Changing baud on both ends while data is held neither leaks it nor loses
  it: once CTS rises, every byte arrives intact at the new rate.
- close() while data is held does not discard it. It blocks until CTS lets
  the data out, then returns, and the reopened port is clean: no stale
  bytes, no stray byte from the reopen, and flow control is back off, so
  a low CTS no longer gates it. How long close() would keep waiting with
  CTS held low was not measured, so this does not assert it blocks, only
  that nothing is lost and that it returns once CTS rises.
- tcdrain() while 1, 2 or 32 bytes are held must stay blocked, and return
  once CTS rises. The firmware reports TX empty a frame time after the TX
  DMA finishes, and with a single byte held the DMA can finish as soon as
  that byte is in the data register, so a one-byte hold is the case where
  drain could return while the byte is still unsent. This is checked at
  1200 and 115200 baud because that delay scales with the baud rate.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS.

Run directly:
    python3 test_rts_cts_gated_transitions.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from functional.rs232.test_rts_cts_flow_control import _has_hardware_cts  # noqa: E402
from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     wait_for_input)

_HELD = bytes(range(32))
_FRESH = bytes(range(100, 132))
_BAUDS = (9600, 230400)
_HOLD = 1.0
_CLOSE_RETURNS_WITHIN = 10.0
_DRAIN_BAUDS = (1200, 115200)
_DRAIN_SIZES = (1, 2, 32)
_DRAIN_HOLD = 1.5
_DRAIN_RETURNS_WITHIN = 5.0


class TestRtsCtsGatedTransitions(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                if p._ser is None:
                    p.open()
                p.set_rtscts(False)
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    tearDown = setUp

    def _gated_directions(self):
        for index, a, b in self.each_pair():
            for direction, sender, receiver in (("a->b", a, b),
                                                ("b->a", b, a)):
                if _has_hardware_cts(sender):
                    yield index, direction, sender, receiver

    def _hold(self, index, direction, sender, receiver) -> None:
        """Leave _HELD queued behind a low CTS with flow control on."""
        configure_pair(sender, receiver, 115200)
        receiver.set_rts(False)
        self.assertTrue(
            wait_for_input(sender, "cts", False),
            f"pair {index} {direction}: sender CTS did not fall")
        sender.set_rtscts(True)
        sender.write(_HELD)
        time.sleep(_HOLD)
        leaked = receiver.read_available()
        self.assertEqual(
            leaked, b"",
            f"pair {index} {direction}: {len(leaked)} byte(s) transmitted "
            f"while CTS was low and flow control on")

    def test_baud_change_while_held_keeps_the_data(self) -> None:
        for baud in _BAUDS:
            for index, direction, sender, receiver in self._gated_directions():
                with self.subTest(baud=baud, pair=index, direction=direction):
                    try:
                        self._hold(index, direction, sender, receiver)
                        sender.configure(baud)
                        receiver.configure(baud)
                        time.sleep(0.5)
                        leaked = receiver.read_available()
                        self.assertEqual(
                            leaked, b"",
                            f"pair {index} {direction}: {len(leaked)} "
                            f"byte(s) appeared when the baud changed to "
                            f"{baud} with CTS still low")
                        receiver.set_rts(True)
                        received = receiver.read_payload(len(_HELD),
                                                         timeout=5.0)
                        self.assertEqual(
                            received, _HELD,
                            f"pair {index} {direction}: held data changed "
                            f"by the baud change to {baud} "
                            f"({describe_mismatch(_HELD, received)})")
                    finally:
                        receiver.set_rts(True)
                        sender.set_rtscts(False)
                        configure_pair(sender, receiver, 115200)

    def test_close_while_held_loses_nothing_and_reopens_clean(self) -> None:
        for index, direction, sender, receiver in self._gated_directions():
            with self.subTest(pair=index, direction=direction):
                try:
                    self._hold(index, direction, sender, receiver)

                    closer = threading.Thread(target=sender.close,
                                              daemon=True)
                    closer.start()
                    time.sleep(1.5)
                    receiver.set_rts(True)
                    closer.join(timeout=_CLOSE_RETURNS_WITHIN)
                    self.assertFalse(
                        closer.is_alive(),
                        f"pair {index} {direction}: close() did not return "
                        f"within {_CLOSE_RETURNS_WITHIN} s of CTS rising")

                    received = receiver.read_payload(len(_HELD), timeout=3.0)
                    self.assertEqual(
                        received, _HELD,
                        f"pair {index} {direction}: held data lost or "
                        f"changed by closing the port "
                        f"({describe_mismatch(_HELD, received)})")
                    time.sleep(0.5)
                    extra = receiver.read_available()
                    self.assertEqual(
                        extra, b"",
                        f"pair {index} {direction}: {len(extra)} extra "
                        f"byte(s) after the held data")

                    sender.open()
                    time.sleep(1.0)
                    stray = receiver.read_available()
                    self.assertEqual(
                        stray, b"",
                        f"pair {index} {direction}: {len(stray)} stray "
                        f"byte(s) appeared when the port was reopened")

                    sender.write(_FRESH)
                    fresh = receiver.read_payload(len(_FRESH), timeout=3.0)
                    self.assertEqual(
                        fresh, _FRESH,
                        f"pair {index} {direction}: reopened port sent "
                        f"wrong data ({describe_mismatch(_FRESH, fresh)})")

                    # Flow control must be off again: a low CTS no longer
                    # gates the reopened port.
                    receiver.set_rts(False)
                    self.assertTrue(wait_for_input(sender, "cts", False))
                    sender.write(_FRESH)
                    ungated = receiver.read_payload(len(_FRESH), timeout=3.0)
                    self.assertEqual(
                        ungated, _FRESH,
                        f"pair {index} {direction}: reopened port still "
                        f"gated by CTS, flow control not reset by the "
                        f"reopen ({describe_mismatch(_FRESH, ungated)})")
                finally:
                    if sender._ser is None:
                        sender.open()
                    receiver.set_rts(True)
                    sender.set_rtscts(False)
                    configure_pair(sender, receiver, 115200)

    def test_drain_waits_for_held_data(self) -> None:
        for baud in _DRAIN_BAUDS:
            for size in _DRAIN_SIZES:
                for index, direction, sender, receiver in \
                        self._gated_directions():
                    with self.subTest(baud=baud, bytes=size, pair=index,
                                      direction=direction):
                        data = _HELD[:size]
                        returned: list[float] = []
                        try:
                            configure_pair(sender, receiver, baud)
                            receiver.set_rts(False)
                            self.assertTrue(
                                wait_for_input(sender, "cts", False),
                                f"pair {index} {direction}: sender CTS did "
                                f"not fall")
                            sender.set_rtscts(True)
                            sender.write(data)

                            start = time.monotonic()

                            def drain() -> None:
                                sender.drain()
                                returned.append(time.monotonic() - start)

                            drainer = threading.Thread(target=drain,
                                                       daemon=True)
                            drainer.start()
                            time.sleep(_DRAIN_HOLD)
                            # Leak first: a byte that really went out would
                            # make an early drain correct, not a failure.
                            leaked = receiver.read_available()
                            self.assertEqual(
                                leaked, b"",
                                f"pair {index} {direction} @ {baud}: "
                                f"{len(leaked)} byte(s) transmitted while "
                                f"CTS was low")
                            if returned:
                                self.fail(
                                    f"pair {index} {direction} @ {baud}: "
                                    f"drain returned after {returned[0]:.3f}"
                                    f" s while {size} byte(s) were held "
                                    f"behind a low CTS and none had reached "
                                    f"the receiver")

                            receiver.set_rts(True)
                            drainer.join(timeout=_DRAIN_RETURNS_WITHIN)
                            self.assertFalse(
                                drainer.is_alive(),
                                f"pair {index} {direction} @ {baud}: drain "
                                f"did not return within "
                                f"{_DRAIN_RETURNS_WITHIN} s of CTS rising")
                            received = receiver.read_payload(size,
                                                             timeout=3.0)
                            self.assertEqual(
                                received, data,
                                f"pair {index} {direction} @ {baud}: held "
                                f"data wrong after the drain "
                                f"({describe_mismatch(data, received)})")
                        finally:
                            receiver.set_rts(True)
                            sender.set_rtscts(False)
                            configure_pair(sender, receiver, 115200)


if __name__ == "__main__":
    unittest.main()
