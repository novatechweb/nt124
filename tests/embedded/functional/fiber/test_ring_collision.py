"""Deliberate rule violation on the fiber multi-drop ring (ECHO): two
ports claim the chain (assert RTS) and transmit at the same time, with
no sequencing between them at all.

Unlike functional/rs485/test_collision.py, this topology has no single
shared electrical bus for two transmitters to contend over -- each hop
is a separate point-to-point optical link, and the working assumption
is that asserting RTS on a port stops *that port's own* relay-through
rather than fighting for a shared medium. That assumption hasn't been
independently verified the way the schematic's claim about RTS and TX
was checked and found wrong -- see FiberRingTestCase's docstring and
project memory project_fiber_rts_does_not_gate_tx.md. Exactly what a given
downstream listener sees when two upstream ports both claim the chain
at once depends on their relative positions and exact timing, and
hasn't been characterized against real hardware -- so this deliberately
does NOT assert on the resulting data shape the way
test_collision_corrupts_data does for RS485. The one requirement this
does check, independent of the exact failure shape: violating the
one-speaker-at-a-time rule must degrade gracefully, never wedge the
chain so a later, completely ordinary transmission can't get through
cleanly.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master,
and at least 3 ports total -- see FiberRingTestCase's docstring in
support.py.

Run directly:
    python3 test_ring_collision.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZE = 256


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


class TestRingCollision(FiberRingTestCase):

    def test_chain_recovers_after_simultaneous_senders(self) -> None:
        ports = list(self.each_port())
        for _, p in ports:
            p.configure(115200)
        if len(ports) < 3:
            self.skipTest("needs at least 3 ports on the ring")

        a_index, b_index = 0, 1
        pattern_a = _pattern_for(a_index)
        pattern_b = _pattern_for(b_index)

        self.clear_all()
        errors: list[Exception] = []

        def speak(index: int, pattern: bytes) -> None:
            try:
                self.speak(index, pattern)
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

        # Let any in-flight bytes from the collision itself finish
        # arriving before starting the clean proof round below -- not
        # part of what's being asserted on here.
        self.clear_all()

        proof_index, _ = ports[2]
        proof_pattern = _pattern_for(proof_index)
        expected = self.expected_receivers(proof_index)

        self.speak(proof_index, proof_pattern)
        for receiver_index in expected:
            if receiver_index == proof_index:
                continue
            with self.subTest(receiver=receiver_index):
                received = self.take(receiver_index, len(proof_pattern),
                                      timeout=3.0)
                self.assertEqual(
                    received, proof_pattern,
                    f"port {receiver_index} didn't cleanly receive port "
                    f"{proof_index}'s transmission after two ports claimed "
                    f"the chain simultaneously -- the chain may not have "
                    f"recovered (got {received!r})")


if __name__ == "__main__":
    unittest.main()
