"""Parity errors on a point-to-point pair.

A parity mismatch is flagged, not dropped: uart_RX() sets RX_P_ERROR
(reported as ACM_CTRL_PARITY in the status header) but the byte is already
in the DMA buffer, so it is still delivered (observed on hardware). Odd and
even parity are always opposite for the same byte, so a receiver set to the
other one flags every byte. What's checked is that nothing is invented and
the link recovers once parity matches.

The parity bit the firmware puts in each RX status header isn't surfaced to
userspace by the kernel driver (nt124_process_status() only acts on DCD),
so what's checked is the delivered data, not the flag. The baud-mismatch test covers the other common source of
framing errors.

BREAK is not tested here because what a receiver sees depends on the card:
it arrives as one 0x00 on RS232 but never reaches the wire on RS422/RS485
(see known_issues/send-break-does-not-drive-dir-or-honor-duration.md). Each
has its own test under functional/rs232/ and functional/rs422/.

Run directly:
    python3 test_parity_mismatch.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import (PairTestCase, describe_mismatch, drain,  # noqa: E402
                     loopback_round_trip, ramp_pattern, write_chunked)

_PARITY_PATTERN = ramp_pattern(64)
_RECOVERY_PATTERN = ramp_pattern(256)


def _is_subsequence(part: bytes, whole: bytes) -> bool:
    remaining = iter(whole)
    return all(b in remaining for b in part)


class TestParityMismatch(PairTestCase):

    def test_parity_mismatch_does_not_corrupt_or_wedge(self) -> None:
        try:
            for index, a, b in self.each_pair():
                for direction, sender, receiver in (("a->b", a, b),
                                                    ("b->a", b, a)):
                    with self.subTest(pair=index, direction=direction):
                        sender.configure(115200, parity="e")
                        receiver.configure(115200, parity="o")
                        drain(receiver)
                        drain(sender)

                        write_chunked(sender, _PARITY_PATTERN)
                        sender.drain()
                        received = receiver.read_until_quiet(quiet=0.5,
                                                              max_wait=3.0)

                        print(f"  pair {index} {direction}: parity mismatch, "
                              f"{len(received)}/{len(_PARITY_PATTERN)} "
                              f"bytes delivered")
                        self.assertTrue(
                            _is_subsequence(received, _PARITY_PATTERN),
                            f"pair {index} {direction}: receiver delivered "
                            f"bytes that weren't sent: {received.hex(' ')}")

                        # Matching parity again: must be clean.
                        receiver.configure(115200, parity="e")
                        drain(receiver)
                        drain(sender)
                        back, echoed = loopback_round_trip(
                            sender, receiver, _RECOVERY_PATTERN)
                        self.assertEqual(
                            echoed, _RECOVERY_PATTERN,
                            f"pair {index} {direction}: link didn't recover "
                            f"once parity matched "
                            f"({describe_mismatch(_RECOVERY_PATTERN, echoed)})")
        finally:
            for _, a, b in self.each_pair():
                a.configure(115200)
                b.configure(115200)


if __name__ == "__main__":
    unittest.main()
