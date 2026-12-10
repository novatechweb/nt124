"""RTS/CTS hardware flow control end to end. With CRTSCTS on, the firmware
gates a port's USART TX on its CTS pin (usbuart_set_flow_control() in
uart.c). On an RS232 null-modem pair that CTS pin is driven by the far
port's RTS, so the gate can be opened and closed from the far end:

- far RTS low, sender flow control on: nothing may be transmitted;
- far RTS raised: everything that was queued arrives, intact and in order;
- far RTS low, sender flow control off: data flows anyway (CTS is ignored).

Only ports 2 and 3 of each card have a hardware CTS pin: port 1 is the
STM32's UART4, which has none, and port 0's CTS is on a GPIO that is not a
USART CTS pin. That asymmetry is a decided, permanent characteristic (no
software TX pause is emulated), so gating is asserted on ports 2 and 3 and
the absence of it is asserted on ports 0 and 1. If a software pause is ever
added for ports 0/1, test_ports_without_hardware_cts_do_not_gate is the one
to flip. Port numbers are taken from the device number modulo 4, which
holds for this fixture's four-port cards numbered consecutively.

Mapping assumed (see test_modem_line_wiring.py): RTS -> far CTS. The
sender's CTS reading is checked first so a cabling fault shows up as that
rather than as a mystery data failure.

Run directly:
    python3 test_rts_cts_flow_control.py
"""
import re
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     ramp_pattern, wait_for_input)

_PORTS_PER_CARD = 4
_HARDWARE_CTS_PORTS = (2, 3)


def _has_hardware_cts(port: Peer) -> bool:
    number = int(re.search(r"(\d+)$", port.device_path).group(1))
    return number % _PORTS_PER_CARD in _HARDWARE_CTS_PORTS

# Small enough to sit in the kernel's TX buffer, so write() returns at
# once even while the firmware holds TX off.
_PATTERN = ramp_pattern(32)
_HOLD = 1.5  # how long to wait for data that should NOT arrive


class TestRtsCtsFlowControl(PairTestCase):

    def setUp(self) -> None:
        for _, a, b in self.each_pair():
            for p in (a, b):
                p.set_rtscts(False)
                p.set_rts(True)
                p.set_dtr(True)
        time.sleep(0.6)

    tearDown = setUp

    def _directions(self, hardware_cts: bool | None = None):
        """Yield (pair, direction, sender, receiver); `hardware_cts` keeps
        only senders that do (True) or do not (False) have a CTS pin."""
        for index, a, b in self.each_pair():
            for direction, sender, receiver in (("a->b", a, b),
                                                ("b->a", b, a)):
                if (hardware_cts is None
                        or _has_hardware_cts(sender) == hardware_cts):
                    yield index, direction, sender, receiver

    def test_data_is_held_until_far_rts_is_raised(self) -> None:
        for index, direction, sender, receiver in self._directions(True):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, 115200)
                receiver.set_rts(False)
                self.assertTrue(
                    wait_for_input(sender, "cts", False),
                    f"pair {index} {direction}: sender CTS did not fall "
                    f"when the far RTS dropped (cabling? see "
                    f"test_modem_line_wiring.py)")

                sender.set_rtscts(True)
                sender.write(_PATTERN)
                time.sleep(_HOLD)
                leaked = receiver.read_available()
                self.assertEqual(
                    leaked, b"",
                    f"pair {index} {direction}: {len(leaked)} byte(s) "
                    f"transmitted while CTS was low and flow control on")

                receiver.set_rts(True)
                self.assertTrue(
                    wait_for_input(sender, "cts", True),
                    f"pair {index} {direction}: sender CTS did not rise "
                    f"when the far RTS was raised")
                received = receiver.read_payload(len(_PATTERN), timeout=3.0)
                self.assertEqual(
                    received, _PATTERN,
                    f"pair {index} {direction}: held data not delivered "
                    f"after CTS rose "
                    f"({describe_mismatch(_PATTERN, received)})")

    def test_turning_flow_control_off_releases_held_data(self) -> None:
        # Data held behind a low CTS must go out when flow control is
        # switched off, without CTS ever rising.
        for index, direction, sender, receiver in self._directions(True):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, 115200)
                receiver.set_rts(False)
                self.assertTrue(wait_for_input(sender, "cts", False))

                sender.set_rtscts(True)
                sender.write(_PATTERN)
                time.sleep(_HOLD)
                leaked = receiver.read_available()
                self.assertEqual(
                    leaked, b"",
                    f"pair {index} {direction}: {len(leaked)} byte(s) "
                    f"transmitted while CTS was low and flow control on")

                sender.set_rtscts(False)
                received = receiver.read_payload(len(_PATTERN), timeout=3.0)
                self.assertEqual(
                    received, _PATTERN,
                    f"pair {index} {direction}: held data not released "
                    f"when flow control was turned off "
                    f"({describe_mismatch(_PATTERN, received)})")

    def test_ports_without_hardware_cts_do_not_gate(self) -> None:
        # Ports 0 and 1 accept the flow-control request but have no CTS
        # pin to gate on, so data goes out regardless (see module docstring).
        for index, direction, sender, receiver in self._directions(False):
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, 115200)
                receiver.set_rts(False)
                self.assertTrue(wait_for_input(sender, "cts", False))

                sender.set_rtscts(True)
                sender.write(_PATTERN)
                received = receiver.read_payload(len(_PATTERN), timeout=3.0)
                self.assertEqual(
                    received, _PATTERN,
                    f"pair {index} {direction}: {sender.device_path} has no "
                    f"hardware CTS but its data was held "
                    f"({describe_mismatch(_PATTERN, received)})")

    def test_cts_is_ignored_with_flow_control_off(self) -> None:
        for index, direction, sender, receiver in self._directions():
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, 115200)
                receiver.set_rts(False)
                self.assertTrue(wait_for_input(sender, "cts", False))

                sender.write(_PATTERN)
                received = receiver.read_payload(len(_PATTERN), timeout=3.0)
                self.assertEqual(
                    received, _PATTERN,
                    f"pair {index} {direction}: data held back by CTS "
                    f"although flow control is off "
                    f"({describe_mismatch(_PATTERN, received)})")

    def test_flow_control_passes_data_while_cts_is_high(self) -> None:
        for index, direction, sender, receiver in self._directions():
            with self.subTest(pair=index, direction=direction):
                configure_pair(sender, receiver, 115200)
                self.assertTrue(wait_for_input(sender, "cts", True))

                sender.set_rtscts(True)
                sender.write(_PATTERN)
                received = receiver.read_payload(len(_PATTERN), timeout=3.0)
                self.assertEqual(
                    received, _PATTERN,
                    f"pair {index} {direction}: flow control on with CTS "
                    f"high still lost data "
                    f"({describe_mismatch(_PATTERN, received)})")


if __name__ == "__main__":
    unittest.main()
