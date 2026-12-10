"""Does asserting RTS stop a port from echoing/relaying incoming
traffic onward to the NEXT port in the chain -- the actual claim the
user made about ECHO mode (confirmed true for port 0 on 2026-10-27, see
project memory project_fiber_rts_does_not_gate_tx.md). This file
generalizes that confirmed result to every non-master port, not just
port 0, to confirm it's a general property of the hardware rather than
something specific to one physical port's transceiver.

For most candidate holders, the check is the same shape as the original
port-0 experiment: every port strictly between the RTS holder and the
master should see nothing from the master's transmission. The one
holder with no such port behind it -- the port immediately before the
master -- is checked differently: via the master's own self-loop-back
(confirmed in test_ring_topology.py), since a broken relay anywhere in
the chain also prevents the master's own transmission from completing
the full physical loop back to itself. That fallback check is
necessarily weaker (assertNotEqual rather than an exact b"" match,
since the precise byte shape of an incomplete self-loop hasn't been
characterized) -- it's only used where the stronger check has no port
left to probe.

A control test confirms the baseline (normal reception, nobody else
asserting RTS) runs first for every holder, since a "didn't arrive"
result during the experiment is only meaningful if the baseline for
that same holder actually passes.

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master,
and at least 2 ports total -- see FiberRingTestCase's docstring in
support.py.

Run directly:
    python3 test_ring_rts_blocks_relay.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import FiberRingTestCase  # noqa: E402

_SIZE = 1024


def _pattern_for(index: int) -> bytes:
    return bytes([0x10 + index]) * _SIZE


def _probes_for(holder_index: int, master_index: int) -> list[int]:
    """Which ports to check for a given RTS holder: every port strictly
    between it and the master, or -- when there's no such port, i.e. the
    holder is the one immediately before the master -- the master's own
    self-loop-back instead. See the module docstring."""
    downstream = list(range(holder_index + 1, master_index))
    return downstream if downstream else [master_index]


class TestRingRtsBlocksRelay(FiberRingTestCase):

    def test_control_probes_receive_normally_without_asserting_rts(self) -> None:
        """Baseline for every candidate holder: confirms normal
        reception before the experiment asserts that holder's RTS. If
        this fails for a given holder, that holder's row in the
        experiment below is meaningless."""
        ports = list(self.each_port())
        if len(ports) < 2:
            self.skipTest("needs at least 2 ports on the ring")
        for _, p in ports:
            p.configure(115200)
        master_index = self.master_index
        pattern = _pattern_for(master_index)

        for holder_index, _ in ports:
            if holder_index == master_index:
                continue
            for probe_index in _probes_for(holder_index, master_index):
                with self.subTest(holder=holder_index, probe=probe_index):
                    self.clear_all()
                    self.speak(master_index, pattern)
                    received = self.take(probe_index, len(pattern), timeout=2.0)
                    self.assertEqual(
                        received, pattern,
                        f"port {probe_index} didn't cleanly receive the "
                        f"master's transmission under normal conditions "
                        f"(port {holder_index}'s RTS not asserted) -- fix "
                        f"this before trusting "
                        f"test_asserting_any_ports_rts_blocks_relay_onward "
                        f"(got {received!r})")

    def test_asserting_any_ports_rts_blocks_relay_onward(self) -> None:
        """The actual experiment, generalized across every non-master
        port: does holding that port's own RTS asserted (without writing
        anything itself) stop the master's transmission from reaching
        everyone behind it? See the module docstring."""
        ports = list(self.each_port())
        if len(ports) < 2:
            self.skipTest("needs at least 2 ports on the ring")
        for _, p in ports:
            p.configure(115200)
        master_index = self.master_index
        pattern = _pattern_for(master_index)

        for holder_index, holder in ports:
            if holder_index == master_index:
                continue
            probes = _probes_for(holder_index, master_index)
            with self.subTest(holder=holder_index):
                self.clear_all()
                holder.set_rts(True)
                try:
                    self.speak(master_index, pattern)
                    for probe_index in probes:
                        if probe_index == master_index:
                            received = self.take(probe_index, len(pattern), timeout=2.0)
                            self.assertNotEqual(
                                received, pattern,
                                f"master port {master_index} received its "
                                f"full self-loop-back even though port "
                                f"{holder_index} (the port immediately "
                                f"before it) was holding RTS asserted "
                                f"(got {received!r})")
                        else:
                            received = self.take(probe_index, 1, timeout=0.5)
                            self.assertEqual(
                                received, b"",
                                f"port {probe_index} received {received!r} "
                                f"from the master even though port "
                                f"{holder_index} -- between it and the "
                                f"master -- was holding RTS asserted")
                finally:
                    holder.set_rts(False)


if __name__ == "__main__":
    unittest.main()
