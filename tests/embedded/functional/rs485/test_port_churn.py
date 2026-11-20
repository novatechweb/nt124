"""Port-churn stability: repeatedly close and reopen one port on the
shared bus -- simulating an application restarting -- and confirm it
still broadcasts to, and receives from, the rest of the bus cleanly after
every reopen (mirrors functional/common/test_port_churn.py for
point-to-point pairs).

Doesn't subclass support.RingTestCase: this test owns the churned port's
open/close lifecycle itself, so it reads wiring/ring.toml directly rather
than reusing a class-level fixture that would conflict with deliberately
closing and reopening a handle to the same device.

Requires wiring/ring.toml -- see wiring/ring.example.toml.

Run directly:
    python3 test_port_churn.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import broadcast_round, load_ring_wiring  # noqa: E402

_CYCLES = 20
_PATTERN = bytes(range(16))


class TestPortChurn(unittest.TestCase):

    def test_reopen_cycles(self) -> None:
        devices = load_ring_wiring()

        for churn_index, churn_device in enumerate(devices):
            with self.subTest(port=churn_index):
                other_ports = [(i, Peer(d)) for i, d in enumerate(devices)
                                if i != churn_index]
                try:
                    for _, p in other_ports:
                        p.open()
                        p.configure(115200)

                    for cycle in range(_CYCLES):
                        churned = Peer(churn_device)
                        churned.open()
                        try:
                            churned.configure(115200)

                            # The reopened port can transmit...
                            for _, p in other_ports:
                                p.flush_input()
                            results = broadcast_round(
                                churned, other_ports, _PATTERN, timeout=2.0)
                            for receiver_index, received in results.items():
                                self.assertEqual(
                                    received, _PATTERN,
                                    f"port {churn_index} cycle {cycle}: port "
                                    f"{receiver_index} saw {received!r} after "
                                    f"reopen")

                            # ...and receive.
                            churned.flush_input()
                            proof_index, proof_sender = other_ports[0]
                            results = broadcast_round(
                                proof_sender, [(churn_index, churned)],
                                _PATTERN, timeout=2.0)
                            self.assertEqual(
                                results[churn_index], _PATTERN,
                                f"port {churn_index} cycle {cycle}: didn't "
                                f"receive from port {proof_index} correctly "
                                f"after reopen")
                        finally:
                            churned.close()
                finally:
                    for _, p in other_ports:
                        p.close()


if __name__ == "__main__":
    unittest.main()
