"""Port-churn stability on the RS422 bus: repeatedly close and reopen one port
-- simulating an application restarting -- and confirm it still transmits and
receives correctly after every reopen. Every port takes a turn as the churned
one, the master and each slave. Mirrors rs485/test_port_churn.py and
test_port_churn_under_traffic.py with the RS422 receiver rule (the master
reaches every slave, a slave reaches only the master), plus a check that
every port that shouldn't hear a transmission heard nothing.

- test_reopen_cycles: the rest of the bus is quiet between cycles.
- test_reopen_cycles_while_bus_stays_busy: the other ports keep transmitting
  among themselves right through the churned port's closed window. A closed
  port's UART keeps receiving (the firmware can't know the host stopped
  listening), so this is the case that matters for
  known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md: reopening must
  recover cleanly however busy the bus was.

Doesn't subclass support.RS422BusTestCase: these tests own the churned port's
open/close lifecycle, so they read wiring/ring.toml directly rather than
using a class-level fixture that would conflict with closing and reopening a
handle to the same device. The number of cycles per port is
NT124_BUS_CHURN_CYCLES (default 10).

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_port_churn.py
"""
import os
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import (broadcast_round, describe_mismatch,  # noqa: E402
                     load_ring_wiring, rs422_bus_expected_receivers)

_CYCLES = int(os.environ.get("NT124_BUS_CHURN_CYCLES", "10"))
_PATTERN = bytes(range(16))
_BACKGROUND_PATTERN = bytes(i % 251 for i in range(4096))


def _role(index: int, count: int) -> str:
    return "master" if index == count - 1 else "slave"


class _ChurnBase(unittest.TestCase):

    def _round(self, peers: dict[int, Peer], sender: int, label: str,
               quiet_port: int | None = None) -> None:
        """`sender` writes _PATTERN; every open expected receiver must get it
        exactly and every other open port must hear nothing. `quiet_port`
        is flushed by reading until genuinely quiet rather than a plain
        flush -- right after reopening into a busy bus, backlog can still
        be trickling in after a flush returns."""
        count = len(self.devices)
        expected = [i for i in rs422_bus_expected_receivers(sender, count)
                    if i in peers]
        time.sleep(0.1)
        for i, p in peers.items():
            if i == quiet_port:
                p.read_until_quiet(quiet=0.2, max_wait=1.0)
            else:
                p.flush_input()

        results = broadcast_round(peers[sender], [(i, peers[i]) for i in expected],
                                  _PATTERN, timeout=2.0)
        problems = [
            f"port {i} ({_role(i, count)}): "
            f"{describe_mismatch(_PATTERN, got)}"
            for i, got in results.items() if got != _PATTERN]
        # Concurrent: each quiet-read takes ~0.4 s.
        silent = [i for i in peers if i not in expected]
        strays: dict[int, bytes] = {}
        threads = [threading.Thread(
            target=lambda i=i: strays.__setitem__(
                i, peers[i].read_until_quiet(quiet=0.2, max_wait=0.5)),
            daemon=True) for i in silent]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        for i in silent:
            stray = strays[i]
            if stray:
                problems.append(f"port {i} ({_role(i, count)}): expected "
                                f"nothing, got {len(stray)} bytes "
                                f"({stray[:16].hex(' ')})")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def _exercise(self, peers: dict[int, Peer], churn_index: int, cycle: int,
                  what: str, quiet_port: int | None = None) -> None:
        """The reopened port transmits, then receives."""
        count = len(self.devices)
        tag = (f"port {churn_index} ({_role(churn_index, count)}) cycle "
               f"{cycle}, {what}")
        self._round(peers, churn_index, f"{tag}: transmitting", quiet_port)
        # A port that can receive: the master hears a slave, a slave hears
        # the master.
        master = count - 1
        proof = master if churn_index != master else 0
        self._round(peers, proof, f"{tag}: receiving from port {proof}",
                    quiet_port)

    def setUp(self) -> None:
        self.devices = load_ring_wiring()


class TestBusPortChurn(_ChurnBase):

    def test_reopen_cycles(self) -> None:
        for churn_index, churn_device in enumerate(self.devices):
            with self.subTest(port=churn_index):
                others = {i: Peer(d) for i, d in enumerate(self.devices)
                          if i != churn_index}
                try:
                    for p in others.values():
                        p.open()
                        p.configure(115200)
                    for cycle in range(_CYCLES):
                        churned = Peer(churn_device)
                        churned.open()
                        try:
                            churned.configure(115200)
                            self._exercise({**others, churn_index: churned},
                                           churn_index, cycle, "bus quiet")
                        finally:
                            churned.close()
                finally:
                    for p in others.values():
                        p.close()


class TestBusPortChurnUnderTraffic(_ChurnBase):

    def _stable_round(self, stable: dict[int, Peer], cycle: int) -> None:
        """One transmission among the still-open ports only -- never the
        port being reopened, so it can overlap with that without breaking
        the one-sender-at-a-time rule. A slave's goes to the master only, so
        when the master is the churned port nobody open is listening."""
        indices = sorted(stable)
        sender = indices[cycle % len(indices)]
        count = len(self.devices)
        receivers = [(i, stable[i])
                     for i in rs422_bus_expected_receivers(sender, count)
                     if i in stable]
        for _, p in receivers:
            p.flush_input()
        broadcast_round(stable[sender], receivers, _BACKGROUND_PATTERN,
                        timeout=2.0)

    def test_reopen_cycles_while_bus_stays_busy(self) -> None:
        for churn_index, churn_device in enumerate(self.devices):
            with self.subTest(port=churn_index):
                stable = {i: Peer(d) for i, d in enumerate(self.devices)
                          if i != churn_index}
                try:
                    for p in stable.values():
                        p.open()
                        p.configure(115200)
                    for cycle in range(_CYCLES):
                        # One round with the bus otherwise quiet, so a reopen
                        # never follows another with nothing in between.
                        self._stable_round(stable, cycle)

                        # Reopen while a second round is in flight (~350 ms
                        # at 115200 baud, enough to overlap open/configure).
                        t = threading.Thread(target=self._stable_round,
                                             args=(stable, cycle + 1),
                                             daemon=True)
                        t.start()
                        churned = Peer(churn_device)
                        try:
                            churned.open()
                            churned.configure(115200)
                            t.join(timeout=5.0)
                            self._exercise({**stable, churn_index: churned},
                                           churn_index, cycle, "bus busy",
                                           quiet_port=churn_index)
                        finally:
                            churned.close()
                finally:
                    for p in stable.values():
                        p.close()


if __name__ == "__main__":
    unittest.main()
