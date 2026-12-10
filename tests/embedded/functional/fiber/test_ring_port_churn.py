"""Port churn on the fiber multi-drop ring (ECHO): repeatedly close and
reopen each port -- simulating an application restarting -- confirming
the chain recovers and keeps relaying correctly on both sides of the
reopened port.

Fiber-specific wrinkle this test exists to cover: Peer.open() always
asserts RTS (see its docstring -- the point-to-point/pairs convention),
which in ECHO mode means "claim the chain instead of relaying." A
reopened port that doesn't immediately deassert RTS again stays
claiming the chain indefinitely, silently cutting off relay for every
port downstream of it -- not a transient blip during reopen, a
permanent wedge until someone notices. This test explicitly restores
relay mode on every reopen, the same way FiberRingTestCase.setUpClass()
does for the initial open, mirroring what any real application opening
a fiber ECHO port needs to do; it does not test what happens if that
step is skipped.

Doesn't subclass support.FiberRingTestCase, for the same reason
functional/rs485/test_port_churn.py doesn't: this test owns the
churned port's open/close lifecycle itself.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master
-- see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_port_churn.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import fiber_expected_receivers, fiber_speak, load_ring_wiring  # noqa: E402

_CYCLES = 10
_PATTERN = bytes(range(16))


class TestRingPortChurn(unittest.TestCase):

    def test_reopen_cycles(self) -> None:
        devices = load_ring_wiring()
        count = len(devices)

        for churn_index, churn_device in enumerate(devices):
            with self.subTest(port=churn_index):
                stable = {i: Peer(d) for i, d in enumerate(devices)
                          if i != churn_index}
                try:
                    for p in stable.values():
                        p.open()
                        p.set_rts(False)
                        p.configure(115200)

                    for cycle in range(_CYCLES):
                        churned = Peer(churn_device)
                        try:
                            churned.open()
                            # Peer.open() always asserts RTS -- see the
                            # module docstring; must be undone immediately
                            # or this port claims the chain forever.
                            churned.set_rts(False)
                            churned.configure(115200)
                            all_ports = dict(stable)
                            all_ports[churn_index] = churned

                            self._assert_round_trip(
                                all_ports, count, churn_index, cycle)
                        finally:
                            churned.close()
                finally:
                    for p in stable.values():
                        p.close()

    def _assert_round_trip(self, all_ports: dict[int, Peer], count: int,
                            churn_index: int, cycle: int) -> None:
        """Confirm the reopened port can both speak and listen correctly
        right after reopening, exercising the chain on both sides of the
        reopen point."""
        for p in all_ports.values():
            p.flush_input()

        # The reopened port speaks; everyone downstream should hear it.
        pattern_out = bytes([cycle & 0xFF]) + _PATTERN
        expected = fiber_expected_receivers(churn_index, count)
        fiber_speak(all_ports[churn_index], pattern_out)
        for receiver_index in expected:
            if receiver_index == churn_index:
                continue
            received = all_ports[receiver_index].read_payload(
                len(pattern_out), timeout=3.0)
            with self.subTest(port=churn_index, cycle=cycle,
                               receiver=receiver_index):
                self.assertEqual(
                    received, pattern_out,
                    f"port {receiver_index} cycle {cycle}: didn't cleanly "
                    f"receive from port {churn_index} right after it "
                    f"reopened (got {received!r})")

        for p in all_ports.values():
            p.flush_input()

        # Someone upstream speaks; the reopened port should still listen
        # correctly. Port 0 reaches every other port, and the master
        # (last port) reaches port 0 -- between the two, one of them is
        # always upstream of churn_index regardless of where it falls in
        # the chain.
        sender_index = (count - 1) if churn_index == 0 else 0
        pattern_in = bytes([0x80 | (cycle & 0xFF)]) + _PATTERN
        fiber_speak(all_ports[sender_index], pattern_in)
        received = all_ports[churn_index].read_payload(
            len(pattern_in), timeout=3.0)
        self.assertEqual(
            received, pattern_in,
            f"port {churn_index} cycle {cycle}: didn't cleanly receive "
            f"from port {sender_index} right after reopening "
            f"(got {received!r})")


if __name__ == "__main__":
    unittest.main()
