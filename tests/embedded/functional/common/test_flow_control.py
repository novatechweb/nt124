"""RTS/CTS flow control request: turning it on and off must round-trip
through the kernel driver to the firmware without losing data or wedging
the port.

Enabling CRTSCTS makes the kernel driver send SET_FLOW_CONTROL (0x90),
which makes the firmware gate that port's USART TX on its CTS pin
(usbuart_set_flow_control() in uart.c). Whether data actually flows while
it's enabled depends on what the CTS pin sees, and the point-to-point
transceiver modes don't carry modem lines -- so what the pin reads on a
given fixture is not something this test assumes. What it does check:

- The port is never left stuck: after flow control is turned off, every
  byte that was queued while it was on arrives intact, and a normal round
  trip works again.
- Whether data flowed *while* enabled is printed for each port, not
  asserted, so a fixture where CTS floats low and one where it floats high
  can both pass and still be told apart in the output.

Run directly:
    python3 test_flow_control.py
"""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, configure_pair, describe_mismatch,  # noqa: E402
                     loopback_round_trip, ramp_pattern)

# Small enough to sit in the kernel's TX buffer, so write() returns
# immediately even if the firmware holds TX off.
_PATTERN = ramp_pattern(32)
_RECOVERY_PATTERN = ramp_pattern(256)
_SETTLE = 1.5


class TestFlowControl(PairTestCase):

    def test_flow_control_toggle_loses_nothing(self) -> None:
        try:
            for index, a, b in self.each_pair():
                for direction, sender, receiver in (("a->b", a, b),
                                                    ("b->a", b, a)):
                    with self.subTest(pair=index, direction=direction):
                        # A failed earlier subtest may have left it on.
                        sender.set_rtscts(False)
                        receiver.set_rtscts(False)
                        configure_pair(sender, receiver, 115200)

                        sender.set_rtscts(True)
                        sender.write(_PATTERN)
                        time.sleep(_SETTLE)
                        while_enabled = receiver.read_available()
                        print(f"  pair {index} {direction}: with flow "
                              f"control on, {len(while_enabled)}/"
                              f"{len(_PATTERN)} bytes flowed")

                        sender.set_rtscts(False)
                        rest = receiver.read_payload(
                            len(_PATTERN) - len(while_enabled), timeout=3.0)
                        received = while_enabled + rest
                        self.assertEqual(
                            received, _PATTERN,
                            f"pair {index} {direction}: bytes queued while "
                            f"flow control was on weren't all delivered "
                            f"after turning it off "
                            f"({describe_mismatch(_PATTERN, received)})")

                        back, echoed = loopback_round_trip(
                            sender, receiver, _RECOVERY_PATTERN)
                        self.assertEqual(
                            echoed, _RECOVERY_PATTERN,
                            f"pair {index} {direction}: link not working "
                            f"normally after flow control was turned off "
                            f"({describe_mismatch(_RECOVERY_PATTERN, echoed)})")
        finally:
            for _, a, b in self.each_pair():
                a.set_rtscts(False)
                b.set_rtscts(False)

    def test_flow_control_on_receiver_does_not_block_incoming_data(self) -> None:
        # Flow control only gates a port's own TX, so enabling it on the
        # receiving side must not stop data arriving at it.
        try:
            for index, a, b in self.each_pair():
                for direction, sender, receiver in (("a->b", a, b),
                                                    ("b->a", b, a)):
                    with self.subTest(pair=index, direction=direction):
                        sender.set_rtscts(False)
                        receiver.set_rtscts(False)
                        configure_pair(sender, receiver, 115200)

                        receiver.set_rtscts(True)
                        sender.write(_RECOVERY_PATTERN)
                        sender.drain()
                        received = receiver.read_payload(
                            len(_RECOVERY_PATTERN), timeout=3.0)
                        self.assertEqual(
                            received, _RECOVERY_PATTERN,
                            f"pair {index} {direction}: receiver with flow "
                            f"control on lost incoming data "
                            f"({describe_mismatch(_RECOVERY_PATTERN, received)})")
                        receiver.set_rtscts(False)
        finally:
            for _, a, b in self.each_pair():
                a.set_rtscts(False)
                b.set_rtscts(False)


if __name__ == "__main__":
    unittest.main()
