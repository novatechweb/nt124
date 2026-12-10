"""Precise outcome of two simultaneous senders on the fiber multi-drop
ring (ECHO), now that the real claim-vs-relay mechanism is understood
(project memory project_fiber_rts_does_not_gate_tx.md): asserting RTS
only disconnects THAT port's own relay stage from the downstream
segment -- it doesn't contend for a shared electrical medium the way
functional/rs485/test_collision.py describes for RS485. That means,
unlike RS485, the outcome of two senders claiming at once should
actually be predictable rather than an unknown garble:

Given two non-master senders A and B with A < B (both hold RTS and
write concurrently, no sequencing between them):
- Receivers strictly between A and B (A < index < B) are unaffected by
  B -- they should see ONLY A's pattern, exactly as if B weren't
  transmitting at all.
- Receivers downstream of B (index > B, including the master) only see
  whatever B is driving at that moment -- B's own claim overrides
  whatever it would otherwise have relayed from A -- so they should see
  ONLY B's pattern, modulo a brief transition artifact (see below).
- Receivers upstream of A (index < A) see nothing from either, same as
  any other sender in this topology.

CONFIRMED on hardware (2026-10-27), with one characterized caveat: the
"downstream of B" receivers consistently saw 8 bytes of A's pattern
followed by a single glitch byte before cleanly settling into B's
pattern for the rest -- identical across every downstream probe, not
random noise. That's A's signal arriving before B's claim actually
engages, plus one corrupted byte at the cutover (the same
single-byte-at-a-transition shape test_ring_break.py already found for
a different transition). A threading.Barrier is used below to start
both senders' actual write()s as close to simultaneously as Python
allows, to separate Python scheduling skew from any remaining
hardware/USB-latency floor; the downstream check tolerates up to
_MAX_LEADING_CONTAMINATION bytes of leading mismatch before requiring a
clean match, rather than demanding a perfect split from byte zero.

functional/fiber/test_ring_collision.py is left unchanged and still
deliberately doesn't predict a shape, since it exists to check that the
chain recovers after a violation regardless of what the exact shape
turns out to be; this file is specifically about whether the shape
itself matches the derived prediction.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master,
and at least 5 ports total (room for an upstream, between, and
downstream probe around senders at index 1 and 3) -- see
FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_simultaneous_senders_shape.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import FiberRingTestCase, write_chunked  # noqa: E402

_SIZE = 2048
# Observed margin was 9 bytes (8 of A + 1 transition glitch) with
# thread-start synchronization alone, before adding the barrier below.
# Generous headroom above that, not a precise bound.
_MAX_LEADING_CONTAMINATION = 32


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


def _speak_synchronized(port: Peer, data: bytes, barrier: threading.Barrier) -> None:
    """Same sequence as support.fiber_speak(), but waits on `barrier`
    after asserting RTS and before writing -- so two callers on separate
    threads start their actual write() as close to simultaneously as
    Python's scheduler allows, isolating Python-side skew from whatever
    hardware/USB-latency floor remains. See the module docstring."""
    port.set_rts(True)
    try:
        barrier.wait(timeout=5.0)
        write_chunked(port, data)
        port.drain()
    finally:
        port.set_rts(False)


class TestRingSimultaneousSendersShape(FiberRingTestCase):

    def test_predicted_shape_of_two_simultaneous_senders(self) -> None:
        ports = list(self.each_port())
        master_index = self.master_index
        if len(ports) < 5 or master_index < 4:
            self.skipTest("needs at least 5 ports, with room for an "
                           "upstream, between, and downstream probe")
        for _, p in ports:
            p.configure(115200)

        a_index, b_index = 1, 3
        pattern_a = _pattern_for(a_index)
        pattern_b = _pattern_for(b_index)

        upstream_probe = 0
        between_probe = 2
        downstream_probes = list(range(b_index + 1, len(ports)))  # incl. master

        self.clear_all()
        errors: list[Exception] = []
        barrier = threading.Barrier(2)

        def speak(index: int, pattern: bytes) -> None:
            try:
                _speak_synchronized(self.ports[index], pattern, barrier)
            except Exception as e:  # surfaced below, not swallowed
                errors.append(e)

        t_a = threading.Thread(target=speak, args=(a_index, pattern_a), daemon=True)
        t_b = threading.Thread(target=speak, args=(b_index, pattern_b), daemon=True)
        t_a.start()
        t_b.start()
        t_a.join(timeout=5.0)
        t_b.join(timeout=5.0)
        if errors:
            raise errors[0]

        with self.subTest(probe=upstream_probe, zone="upstream of both"):
            received = self.take(upstream_probe, 1, timeout=0.5)
            self.assertEqual(
                received, b"",
                f"port {upstream_probe} (upstream of both senders) "
                f"received {received!r}, expected nothing")

        with self.subTest(probe=between_probe, zone="between A and B"):
            received = self.take(between_probe, len(pattern_a), timeout=3.0)
            self.assertEqual(
                received, pattern_a,
                f"port {between_probe} (between sender {a_index} and "
                f"sender {b_index}) should see only {a_index}'s pattern, "
                f"unaffected by {b_index} -- got {received!r}")

        for probe_index in downstream_probes:
            with self.subTest(probe=probe_index, zone="downstream of B"):
                received = self.take(probe_index, len(pattern_b), timeout=3.0)
                self.assertEqual(
                    len(received), len(pattern_b),
                    f"port {probe_index} (downstream of sender {b_index}) "
                    f"received the wrong number of bytes -- got "
                    f"{len(received)}, expected {len(pattern_b)}")
                tail = received[_MAX_LEADING_CONTAMINATION:]
                expected_tail = pattern_b[_MAX_LEADING_CONTAMINATION:]
                self.assertEqual(
                    tail, expected_tail,
                    f"port {probe_index} (downstream of sender {b_index}) "
                    f"still didn't match {b_index}'s pattern beyond the "
                    f"first {_MAX_LEADING_CONTAMINATION} bytes -- this is "
                    f"more than the expected brief transition artifact "
                    f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
