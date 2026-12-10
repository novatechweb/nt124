"""Shared test infrastructure for the nt124 on-target embedded test suite.

Unlike tests/ (the host-side suite, which drives the board over raw USB
from a separate PC, with 4 external USB-to-serial adapters standing in for
"the other end of the wire"), this suite runs directly on the nt124 target
hardware itself, against the in-kernel driver's /dev/ttyNT* device nodes.
On this fixture the cards are wired to each other, so there's no separate
"board" vs "peer" class the way tests/support.py has one -- every port, on
either end of a wired link, is just an ordinary tty.

Different transceiver modes wire the fixture into physically different
shapes -- point-to-point pairs vs. a shared multi-drop ring -- so there are
two fixture base classes, one per shape, each reading its own file under
wiring/: `PairTestCase` (wiring/pairs.toml) and `RingTestCase`
(wiring/ring.toml). Which tests apply to which mode is decided separately,
by modes/*.py -- see run_mode.py.
"""
from __future__ import annotations

import pathlib
import sys
import threading
import time
import tomllib
import unittest

from peer import Peer

WIRING_DIR = pathlib.Path(__file__).parent / "wiring"
PAIRS_FILE = WIRING_DIR / "pairs.toml"
RING_FILE = WIRING_DIR / "ring.toml"


def load_pairs_wiring() -> list[tuple[str, str]]:
    """Read wiring/pairs.toml -> [(device_a, device_b), ...], one entry
    per physically-wired pair of /dev/ttyNT* ports on this fixture.

    Raises unittest.SkipTest if the file is missing or empty, so any test
    that needs it skips cleanly instead of failing with a KeyError.
    """
    if not PAIRS_FILE.exists():
        raise unittest.SkipTest(
            f"{PAIRS_FILE} not found -- copy wiring/pairs.example.toml to "
            f"wiring/pairs.toml and fill in this fixture's point-to-point "
            f"wiring")
    data = tomllib.loads(PAIRS_FILE.read_text())
    pairs = data.get("pair", [])
    if not pairs:
        raise unittest.SkipTest(f"{PAIRS_FILE} has no [[pair]] entries")
    return [(p["a"], p["b"]) for p in pairs]


def load_ring_wiring() -> list[str]:
    """Read wiring/ring.toml -> [device, ...], every /dev/ttyNT* port on
    this fixture's shared multi-drop ring/bus.

    Raises unittest.SkipTest if the file is missing or empty.
    """
    if not RING_FILE.exists():
        raise unittest.SkipTest(
            f"{RING_FILE} not found -- copy wiring/ring.example.toml to "
            f"wiring/ring.toml and fill in this fixture's ring wiring")
    data = tomllib.loads(RING_FILE.read_text())
    ports = data.get("ports", [])
    if not ports:
        raise unittest.SkipTest(f"{RING_FILE} has no `ports` entries")
    return ports


class PairTestCase(unittest.TestCase):
    """Base for tests needing one or more physically-wired point-to-point
    pairs of nt124 ports (wiring/pairs.toml -- shared by more than one
    point-to-point mode, the same way wiring/ring.toml is shared between
    RS485 2-wire and fiber ECHO; whichever mode is currently physically
    patched is whatever this file currently describes). Each pair's two
    ends are opened as plain Peer objects -- the kernel driver makes both
    sides of a link symmetric, unlike the host-side raw-USB suite's
    board/peer split."""

    pairs: list[tuple[Peer, Peer]]

    @classmethod
    def setUpClass(cls) -> None:
        wiring = load_pairs_wiring()
        cls.pairs = []
        for a, b in wiring:
            pa, pb = Peer(a), Peer(b)
            pa.open()
            pb.open()
            cls.pairs.append((pa, pb))

    @classmethod
    def tearDownClass(cls) -> None:
        for pa, pb in cls.pairs:
            pa.close()
            pb.close()

    def each_pair(self):
        """Yield (index, near, far) for each wired pair, paired with
        subTest so each pair's result is reported independently:

            for index, near, far in self.each_pair():
                with self.subTest(pair=index):
                    ...

        Every pair is symmetric -- "near"/"far" is just naming, not a
        hardware distinction. A test that only exercises one direction
        should be paired with one that exercises the reverse, rather than
        assuming one direction working implies the other does too.
        """
        for i, (a, b) in enumerate(self.pairs):
            yield i, a, b


class RS485PairTestCase(PairTestCase):
    """Same fixture shape as PairTestCase (still wiring/pairs.toml, just
    patched for RS485 2-wire point-to-point instead of fiber's full-duplex
    pairs), but electrically half-duplex. Direction switching itself needs
    no test-level handling -- RS485's `dir` GPIO is firmware-autonomous,
    not RTS-gated (see RingTestCase's docstring) -- but tests built on
    this base must still never have both ends of a pair transmitting at
    once: electrically indistinguishable from two senders contending for
    the same shared bus (see project memory
    project_multidrop_bus_no_collision_arbitration.md). Use
    half_duplex_round_trip() instead of loopback_round_trip() for anything
    that isn't a strictly one-directional transfer -- tx_one_way() is
    already safe as-is, since only one side ever transmits during that
    call.
    """


class RingTestCase(unittest.TestCase):
    """Base for tests needing every port on one shared multi-drop bus
    (RS485 2-wire today, fiber ECHO mode later; wiring/ring.toml) rather
    than point-to-point pairs -- any port can see any other port's
    traffic.

    RS485 half-duplex direction switching is NOT RTS-gated: confirmed by
    reading src/project/uart/uart.c, the RS485 driver-enable line is a
    separate `dir` GPIO toggled autonomously by firmware purely around
    real TX activity (asserted when a transmit starts, cleared once
    tx_state is back to TX_IDLE) -- the `rts` GPIO is only ever touched by
    usbuart_set_control_line_state(), i.e. the host-controlled
    ACM_CTRL_RTS modem-status line, which the TX path never reads. That's
    why no functional/rs485/*.py test or broadcast_round() ever toggles
    RTS: a plain write() already gets correct direction switching for
    free. (This class's own RTS-gated speak()/set_rts() calls in
    FiberRingTestCase below are specific to fiber ECHO mode, where RTS
    gates ring relay behavior instead -- see
    project_fiber_rts_does_not_gate_tx.md for how that was pinned down,
    after an earlier, similarly-unverified schematic claim about RTS
    turned out wrong there too.)

    IMPORTANT: at most one port on the bus may transmit at a time. Two
    simultaneous transmitters contend for the same two wires and garble
    each other's data (confirmed by the user) -- the firmware does not
    arbitrate or detect this, so it's purely test-level discipline. A test
    built on this base must serialize every write across *all* ports on
    the bus, not just avoid collisions within one sender/receiver pair.

    Every port is continuously drained by a background thread for the
    whole life of the test class -- not just while a test explicitly
    treats it as "the receiver" for one round. This is load-bearing, not
    an optimization: confirmed via live firmware tracing plus a direct
    hardware experiment (see the investigation that led here), a port
    whose kernel receive buffer is left unread for long enough gets
    throttled by the kernel's generic tty layer; once throttled, the
    firmware can never successfully deliver its own pending status
    packets (including the one tcdrain() waits on), hanging forever. A
    port left idle between its turns as sender/receiver on this shared
    bus is exactly the scenario that triggers it. Test code never reads
    ports[i] directly any more -- use each_port()/take()/clear() instead,
    which all go through this same continuous drain.
    """

    ports: list[Peer]
    _buffers: list[bytearray]
    _buffer_locks: list[threading.Lock]
    _drain_stop: threading.Event
    _drain_threads: list[threading.Thread]

    @classmethod
    def setUpClass(cls) -> None:
        cls.ports = [Peer(p) for p in load_ring_wiring()]
        for p in cls.ports:
            p.open()
        cls._buffers = [bytearray() for _ in cls.ports]
        cls._buffer_locks = [threading.Lock() for _ in cls.ports]
        cls._drain_stop = threading.Event()
        cls._drain_threads = [
            threading.Thread(target=cls._drain_loop, args=(i,), daemon=True)
            for i in range(len(cls.ports))
        ]
        for t in cls._drain_threads:
            t.start()

    @classmethod
    def _drain_loop(cls, index: int) -> None:
        """An uncaught exception here (e.g. pyserial's "device reports
        readiness to read but returned no data" -- confirmed on hardware,
        seen from a transient I/O hiccup) kills this thread permanently:
        unittest's default thread exception handler prints a traceback
        but does not restart it, so every later take() on this port would
        silently return empty/timeout for the rest of the test class with
        no obvious link back to this. Catch and retry instead so one
        transient error doesn't poison every subsequent result on this
        port."""
        port = cls.ports[index]
        lock = cls._buffer_locks[index]
        while not cls._drain_stop.is_set():
            try:
                chunk = port.read_available()
            except Exception as e:
                print(f"[RingTestCase] drain thread for port {index} hit "
                      f"{e!r} -- retrying", file=sys.stderr)
                time.sleep(0.1)
                continue
            if chunk:
                with lock:
                    cls._buffers[index].extend(chunk)

    @classmethod
    def tearDownClass(cls) -> None:
        cls._drain_stop.set()
        for t in cls._drain_threads:
            t.join(timeout=2)
        for p in cls.ports:
            p.close()

    def each_port(self):
        """Yield (index, port) for every port on the ring, paired with
        subTest so each port's result is reported independently. `port`
        is still useful for configure()/write()/drain() -- just never
        read it directly; use take() instead."""
        for i, p in enumerate(self.ports):
            yield i, p

    def clear(self, index: int) -> None:
        """Discard whatever's currently buffered for ports[index] -- the
        continuous-drain replacement for Peer.flush_input(), which only
        clears the OS-level buffer and has no effect on this class's own
        continuously-accumulated one."""
        with self._buffer_locks[index]:
            self._buffers[index].clear()

    def clear_all(self) -> None:
        """clear() every port -- the usual way to start a round clean.

        A plain clear() can race with this class's own continuous
        background drain thread: data received as an uninvolved bystander
        in the previous round can still be sitting in the OS-level serial
        input buffer, not yet pulled into self._buffers[i], at the exact
        moment clear() runs -- clear() only empties the already-drained
        Python accumulator, so that still-pending data survives and lands
        a moment later, contaminating the next round. Confirmed on
        hardware (fiber ECHO ring testing): a whole bystander packet from
        the previous round was found leaking, byte-for-byte intact, into
        the next round's capture without this.

        The fix is to wait, not to touch the port directly: Peer's read
        timeout is 0.2s, so within 0.25s the drain thread is guaranteed at
        least one full read cycle of its own -- pulling anything still
        sitting in the kernel buffer into self._buffers[i] by itself --
        after which the clear() below wipes it out. An earlier version of
        this method also called peer.flush_input() here, but that calls
        tcflush() on the same fd the drain thread's read() is
        concurrently blocked on, which pyserial can't handle safely --
        confirmed on hardware: it raised "device reports readiness to
        read but returned no data" and permanently killed the drain
        thread for the rest of the test class. Letting the drain thread
        do its own draining avoids touching the port from two threads at
        once.
        """
        time.sleep(0.25)
        for i in range(len(self.ports)):
            self.clear(i)

    def take(self, index: int, nbytes: int, timeout: float = 3.0) -> bytes:
        """Wait for at least `nbytes` to accumulate for ports[index] (via
        the continuous background drain), then remove and return exactly
        that many bytes, FIFO -- or fewer, if `timeout` seconds elapse with
        no new bytes arriving. The deadline resets whenever the buffer
        grows, mirroring Peer.read_payload()'s idle-reset semantics --
        otherwise a payload whose total transfer time exceeds `timeout`
        gets truncated even though data is still arriving steadily."""
        deadline = time.monotonic() + timeout
        last_len = -1
        while True:
            with self._buffer_locks[index]:
                cur_len = len(self._buffers[index])
                if cur_len >= nbytes:
                    out = bytes(self._buffers[index][:nbytes])
                    del self._buffers[index][:nbytes]
                    return out
            if cur_len != last_len:
                last_len = cur_len
                deadline = time.monotonic() + timeout
            if time.monotonic() >= deadline:
                break
            time.sleep(0.01)
        with self._buffer_locks[index]:
            out = bytes(self._buffers[index])
            self._buffers[index].clear()
        return out


class FiberRingTestCase(RingTestCase):
    """RingTestCase for the fiber multi-drop ring (ECHO mode) rather than
    RS485. Same wiring/ring.toml fixture, same continuous-draining
    requirement (the kernel-throttle deadlock in
    known_issues/kernel-rx-throttle-can-deadlock-tcdrain.md isn't specific
    to RS485 -- any topology with idle bystander ports can hit it), but a
    fundamentally different topology: NOT a symmetric shared bus where
    every port sees every other port.

    This is a physical daisy-chain, not a bus. wiring/ring.toml's port
    order must match the actual physical cabling sequence (each port's
    fiber-out feeds the next port's fiber-in), and the LAST port in that
    list is, by convention, the one port physically configured (via I2C
    port expander -- a real hardware setting, not something firmware or
    RTS selects) in point-to-point mode rather than ECHO mode. That port
    acts as a non-relaying master/terminator: it sees every transmission
    from every other port (all of them are "upstream" of it in the
    chain), but it never relays anything onward itself. A transmission
    from any other port therefore only reaches the ports listed AFTER
    it, up to and including the master -- not the whole chain. Only the
    master gets a genuine self-loop-back of its own transmission, since
    its own signal is the only one that completes the full physical loop
    back around to its own origin. See expected_receivers().

    Putting the master last (rather than first) means "who receives
    this" is always just "every port at a higher list index than the
    sender" -- no wraparound, no special-casing the master separately.

    Unlike RS485, direction switching here was assumed to be entirely
    host-driven via RTS, the same way the schematic described it -- but
    that description turned out to be wrong in at least one respect
    (confirmed on hardware and by the hardware group,
    2026-10-27: RTS does NOT gate this port's own TX the way the
    schematic claimed -- see project memory
    project_fiber_rts_does_not_gate_tx.md). There is no
    fiber/ECHO-specific firmware code anywhere in src/project/ either
    way -- "ECHO mode" is purely the external fiber transceiver's own
    reaction to the RTS line the host controls via
    usbuart_set_control_line_state(), whatever that reaction actually
    turns out to be. Every test in this suite still asserts RTS before
    writing (see speak()), since that remains the documented intent and
    hasn't caused a problem -- but don't treat "a plain write() does
    nothing without RTS asserted first" as confirmed; it hasn't been
    directly tested, and the sibling claim about what RTS does on
    release was wrong.
    """

    @classmethod
    def setUpClass(cls) -> None:
        super().setUpClass()
        # Peer.open() asserts RTS by default (for the point-to-point
        # null-modem convention); here that would mean every port starts
        # in "speak" mode instead of relay mode, breaking the chain
        # before any test even runs.
        for p in cls.ports:
            p.set_rts(False)

    @property
    def master_index(self) -> int:
        """The last port in wiring/ring.toml, by convention -- see this
        class's docstring."""
        return len(self.ports) - 1

    def expected_receivers(self, sender_index: int) -> list[int]:
        """Which port indices should receive a transmission from
        ports[sender_index], given this topology -- see
        fiber_expected_receivers()."""
        return fiber_expected_receivers(sender_index, len(self.ports))

    def speak(self, index: int, data: bytes) -> None:
        """Assert RTS on ports[index] (claiming the chain instead of
        relaying), write `data`, then release RTS to return to relay
        mode -- see fiber_speak()."""
        fiber_speak(self.ports[index], data)


def fiber_expected_receivers(sender_index: int, port_count: int) -> list[int]:
    """Which port indices should receive a transmission from the port at
    `sender_index`, in the fiber multi-drop ring topology -- see
    FiberRingTestCase's docstring for the full model (the master is the
    last of `port_count` ports, absorbs without relaying, and a
    transmission otherwise only reaches ports listed after the sender).

    A free function, not just a FiberRingTestCase method, so code that
    manages its own Peer objects outside that class -- e.g.
    test_ring_port_churn.py, which owns its own open/close lifecycle the
    same way functional/rs485/test_port_churn.py does -- can still
    compute this without the continuous-draining machinery that class
    requires.
    """
    master_index = port_count - 1
    if sender_index == master_index:
        return list(range(port_count))
    return list(range(sender_index + 1, port_count))


def fiber_speak(port: Peer, data: bytes) -> None:
    """Assert RTS on `port` (claiming the fiber ring's chain instead of
    relaying), write `data`, wait for it to genuinely finish
    transmitting, then release RTS to return to relay mode.

    The drain() before releasing RTS is NOT load-bearing the way an
    earlier version of this docstring claimed (that releasing RTS early
    would truncate the transmission). That claim came from the
    schematic and was confirmed wrong on hardware (2026-10-23,
    logic-analyzer capture: RTS measured dropping ~27ms before an
    in-flight 4096-byte transmission actually finished, with the full
    message still arriving uncorrupted) and independently by the
    hardware group -- see project memory
    project_fiber_rts_does_not_gate_tx.md. Draining before release is
    kept here anyway as cheap defensive practice, not because of a
    confirmed mechanism -- what actually does control the claim-vs-relay
    switch isn't currently known. Free function version of
    FiberRingTestCase's speak() method, for the same reason as
    fiber_expected_receivers().
    """
    port.set_rts(True)
    try:
        write_chunked(port, data)
        port.drain()
    finally:
        port.set_rts(False)


class RS422BusTestCase(RingTestCase):
    """RingTestCase for the RS422 4-wire master/slave bus (wiring/ring.toml).

    The master's TX pair feeds every slave's RX. The slaves' TX pairs are
    wired together and feed the master's RX only. The LAST port in
    wiring/ring.toml is the master (same convention as the fiber ring);
    every other port is a slave, and their order doesn't matter.

    So a master transmission reaches every slave and not the master itself
    (its RX is a separate pair, there is no loop-back), and a slave's
    transmission reaches only the master, never another slave. See
    rs422_bus_expected_receivers().

    The slaves share one TX pair, kept off by each port's `dir` GPIO except
    while it transmits. Two slaves transmitting at once collide (no
    arbitration), so a test must never do that. The master transmitting at
    the same time as one slave is fine: separate pairs. Nothing here is
    RTS-gated; `dir` is firmware-autonomous (see RingTestCase).
    """

    @property
    def master_index(self) -> int:
        """The last port in wiring/ring.toml -- see this class's docstring."""
        return len(self.ports) - 1

    @property
    def slave_indices(self) -> list[int]:
        return list(range(len(self.ports) - 1))

    def expected_receivers(self, sender_index: int) -> list[int]:
        """Which port indices should receive a transmission from
        ports[sender_index] -- see rs422_bus_expected_receivers()."""
        return rs422_bus_expected_receivers(sender_index, len(self.ports))

    def speak(self, index: int, data: bytes) -> None:
        """Write `data` out ports[index] and wait for it to finish."""
        write_chunked(self.ports[index], data)
        self.ports[index].drain()

    def bus_round(self, sender_index: int, data: bytes,
                  timeout: float = 5.0, settle: float = 0.3) -> dict[int, bytes]:
        """ports[sender_index] sends `data`; returns {port index: everything
        that port heard}. The expected receivers are waited on for the whole
        payload (`timeout` is the silence gap, as in take()); then, after
        `settle`, whatever else has arrived on every port is added, so stray
        bytes on a wrong port or extra bytes on a right one are visible."""
        self.clear_all()
        self.speak(sender_index, data)
        heard = {i: b"" for i in range(len(self.ports))}
        for i in self.expected_receivers(sender_index):
            heard[i] = self.take(i, len(data), timeout=timeout)
        time.sleep(settle)
        for i in heard:
            heard[i] += self.take(i, 1 << 16, timeout=0.0)
        return heard

    def check_bus_round(self, sender_index: int, data: bytes, label: str,
                        timeout: float = 5.0, settle: float = 0.3) -> None:
        """bus_round(), failing unless every expected receiver heard exactly
        `data` and every other port heard nothing."""
        heard = self.bus_round(sender_index, data, timeout, settle)
        expected = set(self.expected_receivers(sender_index))
        problems = []
        for i, got in heard.items():
            want = data if i in expected else b""
            if got == want:
                continue
            role = "master" if i == self.master_index else "slave"
            if want:
                detail = describe_mismatch(want, got)
            else:
                detail = (f"expected nothing, got {len(got)} bytes "
                          f"({got[:16].hex(' ')})")
            problems.append(f"port {i} ({role}): {detail}")
        if problems:
            self.fail(f"{label}: " + "; ".join(problems))


def rs422_bus_expected_receivers(sender_index: int, port_count: int) -> list[int]:
    """Which port indices should receive a transmission from the port at
    `sender_index` on the RS422 master/slave bus (the master is the last of
    `port_count` ports): the master reaches every slave, a slave reaches
    only the master. A free function for code that manages its own Peer
    objects outside RS422BusTestCase, as with fiber_expected_receivers()."""
    master_index = port_count - 1
    if sender_index == master_index:
        return list(range(master_index))
    return [master_index]


def drain(peer: Peer, settle: float = 0.1) -> None:
    """Discard any stale buffered bytes on `peer` before a test starts
    reading it for real -- mirrors tests/support.py's drain_port()."""
    time.sleep(settle)
    peer.flush_input()


def configure_pair(near: Peer, far: Peer, baud: int, settle: float = 0.3,
                   **line_format) -> None:
    """Configure both ends of a link, let the line settle, then discard
    whatever arrived meanwhile on both. Reconfiguring a port blips its TX
    pin, which the other end can read as a stray byte -- and the end
    configured first sees the other's blip after it was already configured,
    so flushing each end right after its own configure isn't enough."""
    near.configure(baud, **line_format)
    far.configure(baud, **line_format)
    time.sleep(settle)
    near.flush_input()
    far.flush_input()


def chunk_size_for_baud(baud: int, target_seconds: float = 0.5,
                         bits_per_char: int = 10) -> int:
    """Pick a write() chunk size that takes roughly `target_seconds` to
    drain at `baud` (assuming the common 8N1 framing -- 10 bits/char with
    start+stop; close enough with parity enabled too, given the margin
    between target_seconds and Peer's 2s write_timeout).

    A fixed chunk size tuned for one baud doesn't generalize: 2048 bytes
    drains in ~178ms at 115200 but ~17s at 1200, blowing straight through
    write_timeout even though nothing is actually wrong -- this scales the
    chunk down for slower configured bauds instead.
    """
    return max(1, int(baud * target_seconds / bits_per_char))


def write_chunked(port: Peer, data: bytes) -> None:
    """Write `data` out `port` in chunks rather than one call.

    A single write() of a large payload can block for roughly the whole
    real transmission time at the port's configured baud -- long enough to
    exceed Peer's write_timeout and raise, even though nothing is actually
    wrong. Chunking keeps each individual write() well under that. Mirrors
    tests/support.py's write_while_reading() docstring for the same
    reasoning.
    """
    chunk = chunk_size_for_baud(port.baud)
    for i in range(0, len(data), chunk):
        port.write(data[i:i + chunk])


def loopback_round_trip(near: Peer, far: Peer, pattern: bytes,
                         timeout: float = 2.0,
                         echo_holdback: int = 0) -> tuple[bytes, bytes]:
    """Write `pattern` out `near` on a background thread while a second
    background thread echoes everything `far` receives straight back;
    read the echo back on `near` in the foreground.

    Exercises the full round trip: near TX -> wire -> far RX -> far TX ->
    wire -> near RX. The write happens concurrently with the read (not
    before it) for the same reason tests/support.py's write_while_reading()
    does: neither end has much RX buffering ahead of the far side actually
    draining it, so a blocking write-then-read sequencing can itself stall
    or time out on anything beyond a small payload -- that's a test
    sequencing issue, not a device bug.

    Returns (received, echoed). `received` is what came back on `near`;
    callers should also assert on `echoed` -- what `far` itself actually
    received and relayed -- to confirm this was a real round trip over the
    wire: short or empty `echoed` means the data never reached the far end.
    See tests/support.py's loopback_via_peer() for the same caution on the
    host-side suite.

    By default the echo is store-and-forward with no slack: far's TX runs
    at the same rate as its RX, so any host-side jitter in relaying a
    chunk leaves far's TX idle between writes. `echo_holdback` holds the
    echo back until that many bytes have been received, then relays
    everything immediately after, so far's TX stays that many bytes
    behind its RX and never runs dry. 0 (default) keeps the original
    behavior.
    """
    echoed = bytearray()
    write_error: list[Exception] = []
    stop = threading.Event()

    def echo_loop() -> None:
        pending = bytearray()
        primed = echo_holdback <= 0
        while not stop.is_set() and len(echoed) < len(pattern):
            chunk = far.read_available()
            if chunk:
                echoed.extend(chunk)
                pending.extend(chunk)
                if (primed or len(echoed) >= echo_holdback
                        or len(echoed) >= len(pattern)):
                    primed = True
                    far.write(bytes(pending))
                    pending.clear()

    def writer() -> None:
        try:
            write_chunked(near, pattern)
        except Exception as e:  # surfaced below, not swallowed
            write_error.append(e)

    echo_t = threading.Thread(target=echo_loop, daemon=True)
    write_t = threading.Thread(target=writer, daemon=True)
    echo_t.start()
    write_t.start()
    try:
        received = near.read_payload(len(pattern), timeout=timeout)
    finally:
        stop.set()
        echo_t.join(timeout=1)
        write_t.join(timeout=max(timeout, 1.0) * 2)
        if write_error:
            raise write_error[0]
    return received, bytes(echoed)


def ramp_pattern(size: int, period: int = 251) -> bytes:
    """A counter that wraps every `period` bytes. The default is prime, so
    the wrap never lines up with a 29/32-byte USB packet or buffer boundary,
    and a lost, duplicated or reordered byte shows up as a jump in the
    sequence instead of disappearing into a run of identical bytes."""
    return bytes(i % period for i in range(size))


def describe_mismatch(expected: bytes, got: bytes) -> str:
    """One-line summary of where `got` first diverges from `expected`, for
    assertion messages."""
    shared = min(len(expected), len(got))
    offset = next((i for i in range(shared) if expected[i] != got[i]), shared)
    lo = max(0, offset - 4)
    return (f"got {len(got)}/{len(expected)} bytes, first divergence at "
            f"offset {offset}: expected {expected[lo:offset + 8].hex(' ')} "
            f"got {got[lo:offset + 8].hex(' ')}")


def round_trip_pairs_concurrently(pairs, pattern: bytes, timeout: float = 10.0,
                                   echo_holdback: int = 0):
    """Run loopback_round_trip() on every (index, near, far) in `pairs` at
    the same time, one thread per pair. Returns
    ({index: (received, echoed)}, {index: exception}) -- an exception on one
    pair never hides another pair's result. `echo_holdback` is passed
    through to loopback_round_trip()."""
    results: dict[int, tuple[bytes, bytes]] = {}
    errors: dict[int, Exception] = {}

    def run(index: int, near: Peer, far: Peer) -> None:
        try:
            results[index] = loopback_round_trip(
                near, far, pattern, timeout=timeout,
                echo_holdback=echo_holdback)
        except Exception as e:  # surfaced by the caller, not swallowed
            errors[index] = e

    threads = [threading.Thread(target=run, args=p, daemon=True)
               for p in pairs]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    return results, errors


def check_pair_round(test: unittest.TestCase, label: str, near: Peer, far: Peer,
                      pattern: bytes, result, error) -> None:
    """Assert one pair's round trip (from round_trip_pairs_concurrently())
    came back clean. Each check is its own subTest, so a bad far-side view
    doesn't hide the echo leg's result, and the final check reads and
    reports any stray bytes left on either port -- which also clears them,
    so one bad round can't spill into the next one's data."""
    if error is not None:
        with test.subTest(leg="error"):
            raise error
        return
    received, echoed = result
    with test.subTest(leg="far side"):
        test.assertEqual(
            echoed, pattern,
            f"{label}: far side saw wrong data "
            f"({describe_mismatch(pattern, echoed)})")
    with test.subTest(leg="echo"):
        test.assertEqual(
            received, pattern,
            f"{label}: echo came back wrong "
            f"({describe_mismatch(pattern, received)})")
    with test.subTest(leg="leftover"):
        for name, port in (("near", near), ("far", far)):
            extra = port.read_until_quiet(quiet=0.3, max_wait=1.0)
            test.assertEqual(
                extra, b"",
                f"{label}: {len(extra)} unexpected byte(s) on {name} after "
                f"the round: {extra[:16].hex(' ')}")


def half_duplex_round_trip(near: Peer, far: Peer, pattern: bytes,
                            timeout: float = 2.0) -> tuple[bytes, bytes]:
    """Like loopback_round_trip(), but safe on a half-duplex 2-wire link,
    where both ends transmitting at once would contend for the same pair
    (see RS485PairTestCase's docstring).

    Each leg (near->far, then far->near) is handled the same way
    tx_one_way() handles a one-directional transfer: the writer and the
    corresponding reader run concurrently, since that's safe -- only one
    side is ever driving the wire within a single leg. What makes this
    different from loopback_round_trip() is that the *second* leg doesn't
    start until the first has genuinely finished (drain()), not just been
    handed off -- that's the actual half-duplex constraint:
    loopback_round_trip()'s concurrent write+echo would have both ends
    transmitting simultaneously, which is exactly the "two senders
    contending for the same two wires" scenario that garbles data (see
    project_multidrop_bus_no_collision_arbitration.md). An earlier version
    of this function read `near`'s reply only *after* `far` had already
    finished writing and draining it, instead of concurrently with that
    write -- confirmed on hardware, that silently drops everything past
    whatever fits in the kernel's RX buffer before it's ever read (same
    class of issue loopback_round_trip()'s own docstring warns about),
    not a real half-duplex/electrical problem.

    Returns (received, echoed), same meaning as loopback_round_trip().

    `timeout` bounds the *reader's* silence gap only, same as elsewhere --
    it has nothing to do with how long the writer side takes to physically
    drain a large payload at a slow baud (that's bounded by Peer's own
    write_timeout per chunk, not by this parameter). The writer-thread
    joins below use a large fixed ceiling, not a multiple of `timeout`, so
    a big payload at a slow baud (e.g. 2048 bytes @ 1200 baud ~= 17s to
    drain, one-way) can't make this function return early while its writer
    is still genuinely transmitting -- confirmed on hardware this was
    happening with the read-silence `timeout` reused for that join, which
    silently let the function return before the writer actually finished.
    """
    echoed = bytearray()
    received = bytearray()
    forward_error: list[Exception] = []
    reply_error: list[Exception] = []
    _WRITER_JOIN_CEILING = 120.0  # generous: real bound is Peer's write_timeout per chunk

    def forward_writer() -> None:
        try:
            write_chunked(near, pattern)
            near.drain()
        except Exception as e:  # surfaced below, not swallowed
            forward_error.append(e)

    def forward_reader() -> None:
        try:
            echoed.extend(far.read_payload(len(pattern), timeout=timeout))
        except Exception as e:  # surfaced below, not swallowed
            forward_error.append(e)

    forward_reader_t = threading.Thread(target=forward_reader, daemon=True)
    forward_writer_t = threading.Thread(target=forward_writer, daemon=True)
    forward_reader_t.start()
    forward_writer_t.start()
    forward_writer_t.join(timeout=_WRITER_JOIN_CEILING)
    forward_reader_t.join(timeout=max(timeout, 1.0) * 2)
    if forward_error:
        raise forward_error[0]

    def reply_writer() -> None:
        try:
            write_chunked(far, bytes(echoed))
            far.drain()
        except Exception as e:  # surfaced below, not swallowed
            reply_error.append(e)

    def reply_reader() -> None:
        try:
            received.extend(near.read_payload(len(pattern), timeout=timeout))
        except Exception as e:  # surfaced below, not swallowed
            reply_error.append(e)

    reply_reader_t = threading.Thread(target=reply_reader, daemon=True)
    reply_writer_t = threading.Thread(target=reply_writer, daemon=True)
    reply_reader_t.start()
    reply_writer_t.start()
    reply_writer_t.join(timeout=_WRITER_JOIN_CEILING)
    reply_reader_t.join(timeout=max(timeout, 1.0) * 2)
    if reply_error:
        raise reply_error[0]

    return bytes(received), bytes(echoed)


def broadcast_round(sender: Peer, receivers: list[tuple[int, Peer]], pattern: bytes,
                     timeout: float = 2.0, case: "RingTestCase | None" = None,
                     ) -> dict[int, bytes]:
    """`sender` writes `pattern` once while every receiver in `receivers`
    is read concurrently on its own background thread.

    The concurrent reads matter even though there's only one writer:
    nothing drains a receiver's kernel RX buffer while `sender` is still
    inside its write() otherwise, which could silently drop the tail of a
    large payload before a plain sequential read-after-write ever gets to
    that receiver (same reasoning as loopback_round_trip's concurrent
    write/read, just fanned out to many receivers instead of one echo).
    Chunks the sender's write via write_chunked so it can't block past
    Peer's write_timeout regardless of the configured baud.

    Pass `case` (the RingTestCase instance) when the receivers are also
    managed by a RingTestCase's continuous per-port draining -- then reads
    go through case.take() instead of reading the Peer directly, which is
    required to avoid two things reading the same fd at once (the
    continuous drain thread and this function's own reader), and which is
    what actually prevents a port from ever being left undrained long
    enough to get throttled (see RingTestCase's docstring for why that
    matters). Without `case` (the default), reads go straight to
    receiver.read_payload() as before -- for callers managing their own
    ports outside any RingTestCase, e.g. test_port_churn.py.

    Returns {receiver_index: received_bytes}. Callers choose which ports
    in `receivers` to include -- e.g. every other port on the bus for a
    broadcast check, or just one for a targeted check.
    """
    results: dict[int, bytes] = {}
    write_error: list[Exception] = []

    def reader(index: int, receiver: Peer) -> None:
        if case is not None:
            results[index] = case.take(index, len(pattern), timeout=timeout)
        else:
            results[index] = receiver.read_payload(len(pattern), timeout=timeout)

    def writer() -> None:
        try:
            write_chunked(sender, pattern)
        except Exception as e:  # surfaced below, not swallowed
            write_error.append(e)

    reader_threads = [threading.Thread(target=reader, args=(i, r), daemon=True)
                       for i, r in receivers]
    writer_thread = threading.Thread(target=writer, daemon=True)
    for t in reader_threads:
        t.start()
    writer_thread.start()
    for t in reader_threads:
        t.join(timeout=max(timeout, 1.0) * 2)
    writer_thread.join(timeout=max(timeout, 1.0) * 2)
    if write_error:
        raise write_error[0]
    return results


def two_sender_round(a: Peer, pattern_a: bytes, b: Peer, pattern_b: bytes,
                      receivers: list[tuple[int, Peer]],
                      timeout: float = 3.0,
                      case: "RingTestCase | None" = None) -> dict[int, bytes]:
    """`a` transmits `pattern_a`; as soon as `a` reports it's genuinely
    done (drain()), `b` immediately transmits `pattern_b` -- no settle gap
    in between, the realistic worst case for a half-duplex bus's
    direction-switching. Every receiver in `receivers` is read
    concurrently on its own background thread for the whole sequence (see
    broadcast_round() for why that matters: nothing should sit undrained
    while a transmission is in flight).

    Pass `case` (the RingTestCase instance) to route reads through its
    continuous per-port draining instead of reading the Peer directly --
    see broadcast_round()'s docstring for why. Without it, behaves as
    before (for callers managing their own ports outside a RingTestCase).

    Returns {receiver_index: received_bytes}; a correctly-working bus
    should deliver exactly `pattern_a + pattern_b`, in that order, to
    every receiver. This deliberately never inspects `a` or `b`'s own RX
    -- see test_back_to_back_senders.py's docstring for why that turned
    out not to be a reliable thing to assert on from here.
    """
    expected_len = len(pattern_a) + len(pattern_b)
    results: dict[int, bytes] = {}
    write_error: list[Exception] = []

    def reader(index: int, receiver: Peer) -> None:
        if case is not None:
            results[index] = case.take(index, expected_len, timeout=timeout)
        else:
            results[index] = receiver.read_payload(expected_len, timeout=timeout)

    def writer() -> None:
        try:
            write_chunked(a, pattern_a)
            a.drain()
            write_chunked(b, pattern_b)
            b.drain()
        except Exception as e:  # surfaced below, not swallowed
            write_error.append(e)

    reader_threads = [threading.Thread(target=reader, args=(i, r), daemon=True)
                       for i, r in receivers]
    writer_thread = threading.Thread(target=writer, daemon=True)
    for t in reader_threads:
        t.start()
    writer_thread.start()
    for t in reader_threads:
        t.join(timeout=max(timeout, 1.0) * 2)
    writer_thread.join(timeout=max(timeout, 1.0) * 2)
    if write_error:
        raise write_error[0]
    return results


def simultaneous_round(a: Peer, pattern_a: bytes, b: Peer, pattern_b: bytes,
                        receivers: list[tuple[int, Peer]],
                        timeout: float = 3.0,
                        case: "RingTestCase | None" = None) -> dict[int, bytes]:
    """`a` and `b` write concurrently, with no sequencing between them at
    all -- unlike two_sender_round, which drains `a` before starting `b` to
    model the realistic back-to-back-turns case. This deliberately
    violates the bus's one-sender-at-a-time rule (see RingTestCase's
    docstring) to characterize what happens when it's actually broken; see
    functional/rs485/test_collision.py.

    Pass `case` (the RingTestCase instance) to route reads through its
    continuous per-port draining instead of reading the Peer directly --
    see broadcast_round()'s docstring for why.

    Returns {receiver_index: received_bytes}, read for up to `timeout`
    once both writers have started. There's no guaranteed length: a
    genuine electrical collision can drop or corrupt either sender's
    bytes, so callers should not assume len(pattern_a) + len(pattern_b)
    bytes will actually arrive -- that's the point of this helper.
    """
    expected_len = len(pattern_a) + len(pattern_b)
    results: dict[int, bytes] = {}
    write_errors: list[Exception] = []

    def reader(index: int, receiver: Peer) -> None:
        if case is not None:
            results[index] = case.take(index, expected_len, timeout=timeout)
        else:
            results[index] = receiver.read_payload(expected_len, timeout=timeout)

    def writer(port: Peer, pattern: bytes) -> None:
        try:
            write_chunked(port, pattern)
        except Exception as e:  # surfaced below, not swallowed
            write_errors.append(e)

    reader_threads = [threading.Thread(target=reader, args=(i, r), daemon=True)
                       for i, r in receivers]
    writer_threads = [threading.Thread(target=writer, args=(a, pattern_a), daemon=True),
                       threading.Thread(target=writer, args=(b, pattern_b), daemon=True)]
    for t in reader_threads:
        t.start()
    for t in writer_threads:
        t.start()
    for t in reader_threads:
        t.join(timeout=max(timeout, 1.0) * 2)
    for t in writer_threads:
        t.join(timeout=max(timeout, 1.0) * 2)
    if write_errors:
        raise write_errors[0]
    return results


def tx_one_way(near: Peer, far: Peer, data: bytes, timeout: float = 2.0) -> bytes:
    """`near` writes `data` on a background thread while `far` is read in
    the foreground until quiet. One-way only -- no echo, no round trip."""
    far.flush_input()
    write_error: list[Exception] = []

    def writer() -> None:
        try:
            write_chunked(near, data)
        except Exception as e:  # surfaced below, not swallowed
            write_error.append(e)

    t = threading.Thread(target=writer, daemon=True)
    t.start()
    try:
        return far.read_until_quiet(max_wait=max(timeout, 3.0))
    finally:
        t.join(timeout=max(timeout, 1.0) * 2)
        if write_error:
            raise write_error[0]


MODEM_INPUTS = ("cts", "dsr", "dcd", "ri")


def modem_inputs(port: Peer) -> dict[str, bool]:
    """Current CTS/DSR/DCD/RI as the kernel driver last learned them. The
    firmware pushes a status update after a change, so a read straight
    after one can be stale -- use wait_for_input() to wait for a change."""
    return {name: bool(getattr(port, name)) for name in MODEM_INPUTS}


def wait_for_input(port: Peer, name: str, value: bool,
                   timeout: float = 2.0) -> bool:
    """Poll one modem input until it reads `value`; False on timeout."""
    deadline = time.monotonic() + timeout
    while True:
        if bool(getattr(port, name)) == value:
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.02)


def send_with_break(sender: Peer, receiver: Peer, prefix: bytes,
                    suffix: bytes, duration: float = 0.25) -> bytes:
    """`sender` writes `prefix`, holds a BREAK for `duration` seconds, then
    writes `suffix`; returns everything `receiver` got. Read until quiet
    rather than for a fixed length: a break that reaches the receiver adds a
    byte, and one left in the buffer would corrupt whatever runs next."""
    write_chunked(sender, prefix)
    sender.drain()
    sender.send_break(duration)
    write_chunked(sender, suffix)
    sender.drain()
    return receiver.read_until_quiet(quiet=0.5, max_wait=3.0)
