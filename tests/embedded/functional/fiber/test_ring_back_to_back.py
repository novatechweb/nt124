"""Back-to-back distinct senders on the fiber multi-drop ring (ECHO):
one port transmits, then -- with no settle gap -- a second port
immediately transmits, and every receiver must see exactly the
concatenation of whichever of the two patterns actually reaches it, in
the order they were actually sent -- never a shared "every other port"
expectation the way functional/rs485/test_back_to_back_senders.py has.

Checks both transmission orders for each adjacent pair (the
lower-indexed port speaking first, and the higher-indexed port speaking
first), since -- unlike RS485's shared bus -- which one speaks first
here changes who ends up downstream of what: a receiver's expected
content is always (pattern from whichever speaker it's downstream of,
in the order they actually spoke), computed independently per speaker
via fiber_expected_receivers() rather than assumed symmetric.

Doesn't reuse support.two_sender_round(): that helper assumes every
receiver in its list gets the same `pattern_a + pattern_b`, which only
holds for a true shared bus. speak() is called directly back-to-back
instead -- its own drain()-before-release (see FiberRingTestCase's
docstring) is what guarantees no gap/overlap at the handoff.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master
-- see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_back_to_back.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import FiberRingTestCase, fiber_expected_receivers  # noqa: E402

_SIZE = 1024


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


def _expected_content(receiver_index: int, first_index: int, pattern_first: bytes,
                       second_index: int, pattern_second: bytes,
                       count: int) -> bytes:
    """What `receiver_index` should see, in order: pattern_first's bytes
    if it's downstream of first_index, immediately followed by
    pattern_second's bytes if it's downstream of second_index -- each
    leg computed independently, since the two speakers can have
    different (even disjoint) downstream sets."""
    out = b""
    if receiver_index in fiber_expected_receivers(first_index, count):
        out += pattern_first
    if receiver_index in fiber_expected_receivers(second_index, count):
        out += pattern_second
    return out


class TestRingBackToBack(FiberRingTestCase):

    def test_two_senders_in_a_row_no_corruption(self) -> None:
        ports = list(self.each_port())
        count = len(ports)
        for _, p in ports:
            p.configure(115200)

        for i in range(count - 1):
            for first_index, second_index in ((i, i + 1), (i + 1, i)):
                with self.subTest(first=first_index, second=second_index):
                    self._check_round(first_index, second_index, ports, count)

    def _check_round(self, first_index: int, second_index: int,
                      ports: list[tuple[int, Peer]], count: int) -> None:
        pattern_first = _pattern_for(first_index)
        pattern_second = _pattern_for(second_index)

        expectations = {
            receiver_index: _expected_content(
                receiver_index, first_index, pattern_first,
                second_index, pattern_second, count)
            for receiver_index, _ in ports
            if receiver_index not in (first_index, second_index)
        }

        self.clear_all()
        write_error: list[Exception] = []
        results: dict[int, bytes] = {}

        def writer() -> None:
            try:
                self.speak(first_index, pattern_first)
                self.speak(second_index, pattern_second)
            except Exception as e:  # surfaced below, not swallowed
                write_error.append(e)

        def reader(receiver_index: int, expected: bytes) -> None:
            timeout = 2.0 if expected else 0.5
            results[receiver_index] = self.take(
                receiver_index, max(len(expected), 1), timeout=timeout)

        reader_threads = [
            threading.Thread(target=reader, args=(idx, expected), daemon=True)
            for idx, expected in expectations.items()
        ]
        writer_thread = threading.Thread(target=writer, daemon=True)
        for t in reader_threads:
            t.start()
        writer_thread.start()
        for t in reader_threads:
            t.join(timeout=5.0)
        writer_thread.join(timeout=5.0)
        if write_error:
            raise write_error[0]

        for receiver_index, expected in expectations.items():
            with self.subTest(first=first_index, second=second_index,
                               receiver=receiver_index):
                self.assertEqual(
                    results[receiver_index], expected,
                    f"port {receiver_index}: expected {expected!r} after "
                    f"port {first_index} spoke then port {second_index} "
                    f"immediately after, got {results[receiver_index]!r}")


if __name__ == "__main__":
    unittest.main()
