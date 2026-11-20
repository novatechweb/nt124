"""Wiring check for point-to-point pairs: confirms the data cabling matches
wiring/pairs.toml before anything else is trusted. For every pair, in both
directions, one port writes a pattern that is unique to that sender:

- the far end of that pair must receive exactly the pattern;
- every other open port -- the sender itself, and both ends of every other
  pair -- must hear nothing.

A swapped, crossed or missing cable shows up here by port number instead of
as an unexplained failure in a later test. Run it first on a freshly wired
fixture. It checks the data lines only; modem-line cabling (RS232) is a
separate check.

Requires wiring/pairs.toml -- see wiring/pairs.example.toml.

Run directly:
    python3 test_pair_topology.py
"""
import sys
import threading
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import PairTestCase, describe_mismatch, tx_one_way  # noqa: E402

_SIZE = 32


def _pattern_for(index: int, direction: str) -> bytes:
    base = 0x10 + 2 * index + (1 if direction == "b->a" else 0)
    return bytes([base]) * _SIZE


class TestPairTopology(PairTestCase):

    def _check(self, sender: Peer, receiver: Peer, pattern: bytes,
               label: str) -> None:
        others = [p for pair in self.pairs for p in pair
                  if p is not receiver]
        for p in others:
            p.flush_input()
        got = tx_one_way(sender, receiver, pattern)

        strays: dict[str, bytes] = {}
        threads = [threading.Thread(
            target=lambda p=p: strays.__setitem__(
                p.device_path, p.read_until_quiet(quiet=0.2, max_wait=0.5)),
            daemon=True) for p in others]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        problems = []
        if got != pattern:
            problems.append(f"{receiver.device_path} should receive it -- "
                            f"{describe_mismatch(pattern, got)}")
        for path, data in strays.items():
            if data:
                problems.append(f"{path} expected nothing, got {len(data)} "
                                f"bytes ({data[:16].hex(' ')})")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))

    def test_each_pair_reaches_only_its_partner(self) -> None:
        for pair in self.pairs:
            for p in pair:
                p.configure(115200)
        for index, a, b in self.each_pair():
            for direction, sender, receiver in (("a->b", a, b),
                                                ("b->a", b, a)):
                with self.subTest(pair=index, direction=direction):
                    self._check(
                        sender, receiver, _pattern_for(index, direction),
                        f"pair {index} {direction}: {sender.device_path} "
                        f"sending")


if __name__ == "__main__":
    unittest.main()
