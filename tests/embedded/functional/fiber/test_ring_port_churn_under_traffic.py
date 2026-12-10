"""Port churn while the fiber ring stays busy: like test_ring_port_churn.py,
but the stable ports keep transmitting rounds among themselves right
through the churned port's closed window, instead of going quiet
between cycles.

This matters for the same reason functional/rs485/test_port_churn_under_traffic.py
exists: known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md isn't
RS485-specific -- any topology with idle bystander ports can hit it (see
RingTestCase's docstring) -- and a busy ring means the closed port's own
relay hardware is still physically seeing traffic the whole time it's
closed, since relay doesn't depend on the host tty being open at all
(see FiberRingTestCase's docstring: "there is no fiber/ECHO-specific
firmware code anywhere"). The real requirement isn't "nothing stalls
while closed" -- a transient stall there would be expected, not a bug
-- it's that reopening always recovers cleanly regardless of how busy
the ring was at the moment of reopen.

Stable-round traffic only ever involves ports strictly downstream of
the chosen stable sender, via fiber_expected_receivers() -- a shared-bus
"every other port" assumption (what the RS485 version uses) doesn't
hold here.

Doesn't subclass support.FiberRingTestCase, for the same reason
test_ring_port_churn.py doesn't: this test owns the churned port's
open/close lifecycle itself.

ROOT CAUSE CONFIRMED (2026-10-27): an earlier version of this file hit a
genuine indefinite hang on hardware (no LED activity, required Ctrl-C).
A SIGUSR1 all-threads stack dump (see "Run directly" below) caught it
red-handed: the background round's thread was frozen forever inside
port.drain() (peer.py -> pyserial's flush() -> tcdrain()), called from
fiber_speak(), waiting on the background sender port's own "transmission
complete" status notification. That notification travels over the same
USB pipe as that port's received data -- the exact mechanism in
known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md: if a port's own
kernel receive buffer goes unread long enough, Linux throttles it, and
the firmware's pending status packet (which tcdrain() -- no timeout,
ever -- is waiting on) can then never be delivered.

This file never gave its ports the continuous background draining that
every other fiber test gets for free from FiberRingTestCase/RingTestCase
-- project_rs485_throttle_deadlock_resolved.md's "how to apply" note
predicted exactly this, for exactly this reason: this test's whole point
is churning one port's open/close lifecycle, which doesn't fit
RingTestCase's assumption that every port stays open for the life of the
test class. FIXED by giving every port here (both the "stable" ports and
the churned port itself, across each reopen) the same continuous-drain
protection via _DrainedPort below, just scoped to however long each
individual port happens to be open rather than the whole test class.

CONFIRMED on hardware (2026-10-28): ran standalone, passed clean through
all 10 cycles across every port in the ring, no hang. First pass took
9m29s wall-clock, mostly pure waiting rather than CPU work -- traced to
_DrainedPort.clear() sleeping 0.25s on every call instead of once per
batch (RingTestCase.clear_all()'s established pattern); fixed via
_clear_all() below, which settles once then clears every port passed to
it. Back in modes/fiber_echo.py's TEST_CASES, and reconfirmed clean as
part of a full fiber_echo run (16 tests, 275s total).

Requires wiring/ring.toml, physically patched for the fiber ECHO ring,
with the LAST port in the list configured as the point-to-point master
-- see FiberRingTestCase's docstring in support.py.

Run directly:
    python3 test_ring_port_churn_under_traffic.py
"""
import sys
import threading
import time
import unittest
from pathlib import Path
from typing import Iterable

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent))

from peer import Peer  # noqa: E402
from support import fiber_expected_receivers, fiber_speak, load_ring_wiring  # noqa: E402

_CYCLES = 10
_PATTERN = bytes(range(16))
_BACKGROUND_PATTERN = bytes(i & 0xFF for i in range(4096))


class _DrainedPort:
    """Wraps a Peer with a background thread that continuously reads it
    for as long as it's open -- the same kernel-throttle protection
    RingTestCase gives every port for the whole life of its test class
    (see known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md and
    RingTestCase's docstring in support.py), but scoped to however long
    *this* port happens to be open, since this test's whole point is
    churning one port's open/close lifecycle rather than keeping every
    port open for the whole test.

    `.port` is the underlying Peer, for anything that isn't a data-plane
    read (set_rts, configure, write via fiber_speak/write_chunked) --
    only reads need to go through take()/clear() instead, since those are
    the operations that would otherwise race with this class's own
    background drain thread reading the same fd.
    """

    def __init__(self, device: str):
        self.port = Peer(device)
        self._buffer = bytearray()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def open(self) -> None:
        self.port.open()
        self._stop.clear()
        self._thread = threading.Thread(target=self._drain_loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
        self.port.close()

    def _drain_loop(self) -> None:
        """An uncaught exception here would kill this thread permanently
        with no obvious link back to it -- see RingTestCase._drain_loop's
        docstring for the same reasoning. Catch and retry instead."""
        while not self._stop.is_set():
            try:
                chunk = self.port.read_available()
            except Exception as e:
                print(f"[_DrainedPort] drain thread hit {e!r} -- retrying",
                      file=sys.stderr)
                time.sleep(0.1)
                continue
            if chunk:
                with self._lock:
                    self._buffer.extend(chunk)

    def clear(self) -> None:
        """Discard whatever's accumulated so far. Deliberately does not
        call Peer.flush_input() -- that would race with this same port's
        own drain thread reading the fd concurrently (see
        RingTestCase.clear_all()'s docstring for the exact failure this
        caused there: "device reports readiness to read but returned no
        data", which permanently killed a drain thread).

        Does NOT settle first -- callers clearing more than one port
        together should settle once via _clear_all() instead of relying
        on this method to do it per-port (an earlier version slept here,
        which meant clearing N ports in a loop cost N settles instead of
        one -- see _clear_all())."""
        with self._lock:
            self._buffer.clear()

    def take(self, nbytes: int, timeout: float = 3.0) -> bytes:
        """Wait for at least `nbytes` to accumulate, then remove and
        return exactly that many bytes, FIFO -- or fewer, if `timeout`
        seconds elapse with no new bytes arriving. Same idle-reset
        semantics as RingTestCase.take()/Peer.read_payload()."""
        deadline = time.monotonic() + timeout
        last_len = -1
        while True:
            with self._lock:
                cur_len = len(self._buffer)
                if cur_len >= nbytes:
                    out = bytes(self._buffer[:nbytes])
                    del self._buffer[:nbytes]
                    return out
            if cur_len != last_len:
                last_len = cur_len
                deadline = time.monotonic() + timeout
            if time.monotonic() >= deadline:
                break
            time.sleep(0.01)
        with self._lock:
            out = bytes(self._buffer)
            self._buffer.clear()
        return out


def _clear_all(ports: Iterable[_DrainedPort]) -> None:
    """Settle once, then clear() every port in `ports` -- same reasoning
    as RingTestCase.clear_all()'s docstring (sleeping past Peer's 0.2s
    read timeout first guarantees each port's drain thread has already
    pulled anything still sitting in its kernel buffer into its own
    accumulator before this clears it), just batched across however many
    ports are passed instead of sleeping once per port."""
    time.sleep(0.25)
    for p in ports:
        p.clear()


class TestRingPortChurnUnderTraffic(unittest.TestCase):

    def test_reopen_cycles_while_ring_stays_busy(self) -> None:
        devices = load_ring_wiring()
        count = len(devices)

        for churn_index, churn_device in enumerate(devices):
            with self.subTest(port=churn_index):
                stable = {i: _DrainedPort(d) for i, d in enumerate(devices)
                          if i != churn_index}
                try:
                    for p in stable.values():
                        p.open()
                        p.port.set_rts(False)
                        p.port.configure(115200)

                    for cycle in range(_CYCLES):
                        # One round among the stable ports with the ring
                        # otherwise quiet, so a reopen never has to
                        # immediately follow another reopen with nothing
                        # in between.
                        self._stable_round(stable, count, cycle)

                        # Reopen the churned port while a second stable
                        # round is actively in flight.
                        t = threading.Thread(
                            target=self._stable_round,
                            args=(stable, count, cycle + 1), daemon=True)
                        t.start()
                        churned = _DrainedPort(churn_device)
                        try:
                            churned.open()
                            # Peer.open() always asserts RTS -- must be
                            # undone immediately or this port claims the
                            # chain forever, same gotcha as
                            # test_ring_port_churn.py.
                            churned.port.set_rts(False)
                            churned.port.configure(115200)
                            t.join(timeout=8.0)
                            if t.is_alive():
                                # Must actually wait for it to finish
                                # before anything below (including the
                                # outer loop's `finally: p.close()` on a
                                # later churn_index) touches these same
                                # stable ports -- an earlier version of
                                # this check called self.fail() without
                                # joining first, which let the orphaned
                                # thread keep running and crash with
                                # AttributeError once a later iteration
                                # closed the port out from under it.
                                t.join()
                                self.fail(
                                    f"port {churn_index} cycle {cycle}: the "
                                    f"background stable round took longer "
                                    f"than 8s to finish -- should no longer "
                                    f"happen now that every port is "
                                    f"continuously drained (see the module "
                                    f"docstring)")

                            self._assert_round_trip(
                                stable, churn_index, churned, count, cycle)
                        finally:
                            churned.close()
                finally:
                    for p in stable.values():
                        p.close()

    @staticmethod
    def _stable_round(stable: dict[int, _DrainedPort], count: int, cycle: int) -> None:
        """One round among the still-open stable ports only -- never
        involves the churned port, so this can run concurrently with its
        reopen without violating the one-speaker-at-a-time rule.

        Reads every receiver concurrently via take() -- each _DrainedPort
        has its own background thread and lock-protected buffer, so this
        no longer risks two readers touching the same fd at once the way
        an earlier version (reading Peer.read_payload() directly) did.
        Kept concurrent anyway to bound total wall-clock time across
        several receivers, matching support.broadcast_round()'s pattern.
        """
        stable_indices = sorted(stable.keys())
        sender_index = stable_indices[cycle % len(stable_indices)]
        receivers = [i for i in fiber_expected_receivers(sender_index, count)
                     if i in stable and i != sender_index]
        _clear_all(stable[i] for i in receivers)

        def reader(i: int) -> None:
            stable[i].take(len(_BACKGROUND_PATTERN), timeout=2.0)

        reader_threads = [threading.Thread(target=reader, args=(i,), daemon=True)
                           for i in receivers]
        for t in reader_threads:
            t.start()
        fiber_speak(stable[sender_index].port, _BACKGROUND_PATTERN)
        for t in reader_threads:
            t.join(timeout=4.0)

    def _assert_round_trip(self, stable: dict[int, _DrainedPort], churn_index: int,
                            churned: _DrainedPort, count: int, cycle: int) -> None:
        """Confirm the reopened port can both speak and listen correctly,
        exercising the ring on both sides of the reopen point -- same
        shape as test_ring_port_churn.py's check."""
        all_ports = dict(stable)
        all_ports[churn_index] = churned
        _clear_all(all_ports.values())

        # The reopened port speaks; everyone downstream should hear it.
        pattern_out = bytes([cycle & 0xFF]) + _PATTERN
        receivers = [i for i in fiber_expected_receivers(churn_index, count)
                     if i != churn_index]
        results: dict[int, bytes] = {}

        def reader(i: int) -> None:
            results[i] = all_ports[i].take(len(pattern_out), timeout=3.0)

        reader_threads = [threading.Thread(target=reader, args=(i,), daemon=True)
                           for i in receivers]
        for t in reader_threads:
            t.start()
        fiber_speak(all_ports[churn_index].port, pattern_out)
        for t in reader_threads:
            t.join(timeout=5.0)

        for receiver_index in receivers:
            with self.subTest(port=churn_index, cycle=cycle,
                               receiver=receiver_index):
                received = results.get(receiver_index, b"")
                self.assertEqual(
                    received, pattern_out,
                    f"port {receiver_index} cycle {cycle}: didn't cleanly "
                    f"receive from port {churn_index} after reopen while "
                    f"the ring stayed busy (got {received!r})")

        _clear_all(all_ports.values())

        # Someone upstream speaks; the reopened port should still listen
        # correctly. Port 0 reaches every other port, and the master
        # (last port) reaches port 0.
        sender_index = (count - 1) if churn_index == 0 else 0
        pattern_in = bytes([0x80 | (cycle & 0xFF)]) + _PATTERN
        fiber_speak(all_ports[sender_index].port, pattern_in)
        received = all_ports[churn_index].take(len(pattern_in), timeout=3.0)
        self.assertEqual(
            received, pattern_in,
            f"port {churn_index} cycle {cycle}: didn't cleanly receive "
            f"from port {sender_index} after reopen while the ring "
            f"stayed busy (got {received!r})")


if __name__ == "__main__":
    unittest.main()
