"""Parity mismatch on the RS422 bus: one slave is deliberately set to the
opposite parity from the rest of the bus (master included). Odd and even
parity are always opposite for the same byte, so that slave's USART flags
every byte it receives, and every byte the master receives from it.

As in functional/common/test_parity_mismatch.py, a parity error is
flagged, not dropped (uart_RX() sets RX_P_ERROR, but the byte is already in
the DMA buffer and is still delivered), and the flag isn't surfaced to
userspace by the kernel driver, so only the delivered data is checked at
the mismatched receiver: nothing may be invented (what arrives must be a
subsequence of what was sent) and nothing may hang. Everything else is
exact. For every slave in turn, with that slave mismatched:

- the master sends: every other slave must receive the pattern intact, the
  master nothing, and the mismatched slave nothing but pattern bytes (on
  hardware it delivered all of them);
- the mismatched slave sends: no slave may hear anything and the master must
  receive the pattern intact (the master flags a parity error on every
  byte, but delivers them). This is stricter than the mismatched-receiver
  case, and it passed on hardware, so the check is exact;
- another slave sends: the master must receive it intact and nobody else
  anything -- the mismatch must not disturb it;
- after parity is restored, the master and the slave each get through
  cleanly again.

Requires wiring/ring.toml, patched for the RS422 4-wire bus -- see
RS422BusTestCase's docstring in support.py.

Run directly:
    python3 test_bus_parity_mismatch.py
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from support import RS422BusTestCase, ramp_pattern  # noqa: E402

_PATTERN = ramp_pattern(64)
_RECOVERY_PATTERN = ramp_pattern(256)
_TIMEOUT = 1.0


def _is_subsequence(part: bytes, whole: bytes) -> bool:
    remaining = iter(whole)
    return all(b in remaining for b in part)


class TestBusParityMismatch(RS422BusTestCase):

    def _configure_all(self, victim: int, victim_parity: str) -> None:
        for i, port in self.each_port():
            port.configure(115200, parity=victim_parity if i == victim
                           else "e")

    def _check_sent(self, sender: int, victim: int, label: str) -> None:
        """`sender` sends; every expected receiver other than `victim` must
        get the pattern intact, every other port nothing, and `victim`, if
        it's a receiver, only bytes that were sent."""
        heard = self.bus_round(sender, _PATTERN, timeout=_TIMEOUT)
        expected = set(self.expected_receivers(sender))
        problems = []
        for i, got in heard.items():
            if i == victim and i in expected:
                print(f"  {label}: port {i} delivered {len(got)}/"
                      f"{len(_PATTERN)} bytes")
                if not _is_subsequence(got, _PATTERN):
                    problems.append(f"port {i} delivered bytes that weren't "
                                    f"sent: {got.hex(' ')}")
                continue
            want = _PATTERN if i in expected else b""
            if got != want:
                problems.append(
                    f"port {i}: expected "
                    f"{'the pattern' if want else 'nothing'}, got "
                    f"{len(got)} bytes ({got[:16].hex(' ')})")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_parity_mismatch_does_not_corrupt_or_wedge(self) -> None:
        master = self.master_index
        try:
            for victim in self.slave_indices:
                other = next(i for i in self.slave_indices if i != victim)
                with self.subTest(slave=victim):
                    self._configure_all(victim, "o")
                    desc = f"slave {victim} at odd parity on an even bus"

                    self._check_sent(master, victim,
                                     f"master sending, {desc}")
                    self._check_sent(victim, victim,
                                     f"slave {victim} sending, {desc}")
                    self.check_bus_round(
                        other, _PATTERN, f"slave {other} sending while {desc}")

                    self._configure_all(victim, "e")
                    self.check_bus_round(
                        master, _RECOVERY_PATTERN,
                        f"master sending after slave {victim}'s parity "
                        f"matched again")
                    self.check_bus_round(
                        victim, _RECOVERY_PATTERN,
                        f"slave {victim} sending after its parity matched "
                        f"again")
        finally:
            for _, port in self.each_port():
                port.configure(115200)


if __name__ == "__main__":
    unittest.main()
