"""Back-to-back distinct senders: port A transmits a recognizable
pattern, then -- with no settle gap -- port B immediately transmits a
different recognizable pattern. Every OTHER port on the bus must receive
A's complete pattern immediately followed by B's, in order, with nothing
missing, extra, or corrupted.

This replaces an earlier attempt (test_self_echo_suppression.py, removed)
that tried to prove a transmitting port's own RX sees literally zero
bytes of its own data. That turned out not to be reliably testable from
here: for a large payload, Peer.flush_input() (tcflush/TCIFLUSH)
consistently left a small, fixed-size residue behind on the sender's own
port no matter how long a settle delay was inserted first. That residue
turned out to be a real, confirmed deadlock, not a test artifact: a port
left undrained long enough gets throttled by the kernel's generic tty
layer, and once throttled, the firmware can never successfully deliver
its own pending status packets (including the one tcdrain() waits on) --
confirmed via live firmware tracing (stuck retrying the same status-send
line hundreds of thousands of times) plus a direct experiment (a plain
read() from the stuck port immediately unblocked it). The fix is
RingTestCase's continuous per-port draining -- see its docstring.

What actually matters -- and what this checks -- doesn't require
asserting anything about a transmitting port's own RX at all: do two
back-to-back transmissions on this half-duplex bus arrive at every
listener correctly, without corrupting or bleeding into each other? A
pure listener has no flush/throttle history of its own driving to worry
about, which is what makes this a reliable thing to check from here.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_back_to_back_senders.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RingTestCase, two_sender_round  # noqa: E402

_SIZE = 4096


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


def _describe_mismatch(received: bytes, expected: bytes) -> str:
    """Summarize exactly where/how two same-length byte strings differ --
    the span of mismatched indices and the distinct byte values on each
    side -- instead of dumping thousands of bytes of raw content into a
    failure message."""
    if len(received) != len(expected):
        return f"length mismatch: got {len(received)}, expected {len(expected)}"
    diffs = [i for i in range(len(received)) if received[i] != expected[i]]
    if not diffs:
        return "no mismatch"
    first, last = diffs[0], diffs[-1]
    got_values = sorted(set(received[first:last + 1]))
    want_values = sorted(set(expected[first:last + 1]))
    return (f"{len(diffs)}/{last - first + 1} bytes wrong within span "
            f"[{first}:{last + 1}] -- got {[hex(v) for v in got_values]}, "
            f"expected {[hex(v) for v in want_values]}")


class TestBackToBackSenders(RingTestCase):

    def test_two_senders_in_a_row_no_corruption(self) -> None:
        ports = list(self.each_port())
        n = len(ports)
        for _, p in ports:
            p.configure(115200)

        for i in range(n):
            a_index, a = ports[i]
            b_index, b = ports[(i + 1) % n]
            pattern_a = _pattern_for(a_index)
            pattern_b = _pattern_for(b_index)
            expected = pattern_a + pattern_b
            receivers = [(idx, p) for idx, p in ports
                         if idx not in (a_index, b_index)]

            self.clear_all()

            results = two_sender_round(a, pattern_a, b, pattern_b, receivers,
                                        case=self)

            for receiver_index, received in results.items():
                with self.subTest(a=a_index, b=b_index, receiver=receiver_index):
                    if received != expected:
                        self.fail(
                            f"port {receiver_index}: expected port {a_index}'s "
                            f"data immediately followed by port {b_index}'s -- "
                            f"{_describe_mismatch(received, expected)}")


if __name__ == "__main__":
    unittest.main()
