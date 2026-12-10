"""Port churn while the rest of the bus stays busy: like test_port_churn.py,
but the stable ports keep transmitting broadcast rounds among themselves
right through the churned port's closed window, instead of going quiet
between cycles.

This matters specifically because of
known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md: closing a port's
tty stops its read URBs, the same precondition that deadlock needs, and a
busy bus means the closed port's own UART RX hardware is still receiving
everyone else's traffic the whole time it's closed (the firmware has no
way to know the host isn't listening). The real requirement this checks
isn't "nothing gets stuck while closed" -- a transient stall there would
be expected, not a bug -- it's that reopening always recovers cleanly
regardless of how busy the bus was at the moment of reopen.

Doesn't subclass support.RingTestCase, for the same reason
test_port_churn.py doesn't: this test owns the churned port's open/close
lifecycle itself.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_port_churn_under_traffic.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import broadcast_round, drain, load_ring_wiring  # noqa: E402

_CYCLES = 10
_PATTERN = bytes(range(16))
_BACKGROUND_PATTERN = bytes(i & 0xFF for i in range(4096))


class TestPortChurnUnderTraffic(unittest.TestCase):

    def test_reopen_cycles_while_bus_stays_busy(self) -> None:
        devices = load_ring_wiring()

        for churn_index, churn_device in enumerate(devices):
            with self.subTest(port=churn_index):
                stable_ports = [(i, Peer(d)) for i, d in enumerate(devices)
                                 if i != churn_index]
                try:
                    for _, p in stable_ports:
                        p.open()
                        p.configure(115200)

                    for cycle in range(_CYCLES):
                        # One round among the stable ports with the bus
                        # otherwise quiet, so a reopen never has to
                        # immediately follow another reopen with nothing
                        # in between.
                        self._stable_round(stable_ports, cycle)

                        # Reopen the churned port while a second stable
                        # round is actively in flight -- a ~350ms window
                        # at 115200 baud, long enough to reliably overlap
                        # with open()/configure().
                        t = threading.Thread(
                            target=self._stable_round,
                            args=(stable_ports, cycle + 1), daemon=True)
                        t.start()
                        churned = Peer(churn_device)
                        try:
                            churned.open()
                            churned.configure(115200)
                            t.join(timeout=5.0)

                            # The reopened port can transmit...
                            for _, p in stable_ports:
                                drain(p)
                            results = broadcast_round(
                                churned, stable_ports, _PATTERN, timeout=2.0)
                            for receiver_index, received in results.items():
                                self.assertEqual(
                                    received, _PATTERN,
                                    f"port {churn_index} cycle {cycle}: port "
                                    f"{receiver_index} saw {received!r} after "
                                    f"reopen while the bus stayed busy")

                            # ...and receive. A plain flush_input() isn't
                            # reliable right after reopening into a busy
                            # bus: backlog that piled up while closed can
                            # still be trickling in over USB after the
                            # flush call returns (see
                            # known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md
                            # for why a closed port can accumulate a
                            # backlog in the first place). Read until
                            # genuinely quiet instead of a single
                            # snapshot-and-discard.
                            churned.read_until_quiet(quiet=0.2, max_wait=1.0)
                            proof_index, proof_sender = stable_ports[0]
                            results = broadcast_round(
                                proof_sender, [(churn_index, churned)],
                                _PATTERN, timeout=2.0)
                            self.assertEqual(
                                results[churn_index], _PATTERN,
                                f"port {churn_index} cycle {cycle}: didn't "
                                f"receive from port {proof_index} correctly "
                                f"after reopen while the bus stayed busy")
                        finally:
                            churned.close()
                finally:
                    for _, p in stable_ports:
                        p.close()

    @staticmethod
    def _stable_round(stable_ports: list[tuple[int, Peer]], cycle: int) -> None:
        """One broadcast round among the still-open stable ports only --
        never involves the port currently being closed/reopened, so this
        can run concurrently with that without violating the
        one-sender-at-a-time rule."""
        sender_index, sender = stable_ports[cycle % len(stable_ports)]
        receivers = [(i, p) for i, p in stable_ports if i != sender_index]
        for _, p in receivers:
            p.flush_input()
        broadcast_round(sender, receivers, _BACKGROUND_PATTERN, timeout=2.0)


if __name__ == "__main__":
    unittest.main()
