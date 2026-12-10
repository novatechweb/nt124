# nt124 on-target embedded test suite

Hardware-in-the-loop tests that run **on the nt124 target machine itself**,
against the in-kernel driver's `/dev/ttyNT*` device nodes -- as opposed to
`tests/` (the host-side suite), which drives the board over raw USB from a
separate PC, using `pylibusb`, 4 external USB-to-serial adapters as
"peers", and a BusPirate to switch the transceiver's mode.

This suite exists because that's not how the cards are actually used in
the field: here, nt124 cards are installed in a real fixture and wired
directly to each other -- fiber to start, other transceiver modes (RS232,
RS485, RS422) later -- and the kernel driver is the real interface a
deployed system would use. Because of that:

- There's no separate "board" vs "peer" split the way `tests/support.py`
  has one. Both ends of every wired link are nt124 ports, reached through
  the kernel driver exactly the same way -- so `peer.py` here is the only
  port abstraction needed, used symmetrically on both sides.
- No `pylibusb`/raw USB, no `tests/nt124usb`. Everything goes through
  ordinary termios, via `pyserial`.
- No per-port USB permissions/udev rule needed either, for the same
  reason: this isn't claiming a raw USB interface.

## The scope this is meant to grow into

Each card type (fiber, RS232, RS485, RS422) has several transceiver modes,
and not every test applies to every mode:

- **Fiber**: point-to-point (current fixture) and multi-drop ring (ECHO,
  planned next). Point-to-point is full-duplex, pairs of ports. ECHO is a
  shared bus -- RTS cuts off a port's own RX so its TX can flow, so
  half-duplex-shaped tests are needed, not a reuse of point-to-point's.
- **RS232**: a normal mode where DTR/DSR are real lines, a mode where one
  of those pins instead outputs a fixed 5V (not really testable beyond
  confirming DTR/DSR stops working), and an IRIG mode (not testable over
  the normal serial path either). The normal mode is covered on null-modem
  pairs (`rs232_point_to_point`, `wiring/pairs.toml`): the shared pair tests
  plus `functional/rs232/`, which exercises the modem lines the other cards
  don't have:
  - `test_modem_line_wiring.py` -- what RTS and DTR each drive on the far
    port (RTS -> far CTS, DTR -> far DSR and DCD, nothing on the driving
    port or on any other pair) and that every input returns when the output
    is dropped. Run it right after `functional/common/test_pair_topology.py`
    on a freshly cabled fixture.
  - `test_modem_line_events.py` -- every output change reaches the far
    input (RTS: CTS and RI; DTR: DSR and DCD), repeatedly, in a fast burst,
    with both outputs at once, and while data is flowing. RI is also checked
    wherever the far inputs are, in the open/close, reconfigure and toggling
    tests below.
  - `test_rts_cts_flow_control.py` -- CTS gating of the transmitter. Only
    ports 2 and 3 of each card have a USART CTS pin and hold their data
    while CTS is low; ports 0 and 1 read CTS as a plain input and don't
    gate (a decided, permanent asymmetry). Also checks that turning flow
    control off releases data held behind a low CTS.
  - `test_rts_cts_mid_stream.py` -- the same gating while a 16 KB stream is
    already running: the far RTS is dropped three times mid-transfer, nothing
    may arrive while CTS is low, and the stream must resume with every byte
    intact. Ports 0 and 1 must keep streaming with the far RTS low. Turning
    flow control on mid-stream with CTS low must halt it, and turning it off
    must release the rest. Chattering the far RTS every 10 ms and every
    50 ms for a whole stream must still deliver every byte exactly once and
    in order. The sender writes in small chunks, because one
    long `write()` blocked by the gate would hit the 2 s write timeout and
    cut the stream short.
  - `test_rts_cts_both_ends.py` -- both ends of a link with flow control on,
    streaming to each other and gating each other's transmitter. The two
    RTS lines are dropped and raised in an interleaved order, each end taking
    the first role in turn, and both streams must arrive exactly. Only pairs
    with a hardware CTS pin at both ends (ports 2 and 3) take part.
  - `test_rts_cts_gated_transitions.py` -- data held behind a low CTS (ports
    2 and 3) across a baud change on both ends, which must neither leak nor
    lose it, and across `close()`, which must lose nothing, return once CTS
    rises and leave a reopened port that is clean and no longer gated. It also
    checks that `tcdrain()` stays blocked while 1, 2 or 32 bytes are held,
    at 1200 and 115200 baud. The 1-byte case caught a firmware bug (TX empty
    reported while the byte was still held), fixed by waiting for the USART
    TC flag before reporting TX empty.
  - `test_open_close_lines.py` -- closing a port drops the far end's CTS, DSR
    and DCD, and reopening raises them again.
  - `test_lines_across_reconfigure.py` -- changing baud or frame format on a
    port does not glitch its RTS and DTR as seen at the far end, held high or
    held low.
  - `test_lines_toggled_while_transmitting.py` -- a port toggling its own
    RTS and DTR during a bulk transmit, alone and with both ends busy, must
    not corrupt data (status updates share the far port's IN endpoint with
    the incoming data).
  - `test_concurrent_pairs_with_modem_toggling.py` -- all four pairs streaming
    in both directions at once while every port toggles its own RTS and DTR.
    The firmware coalesces status updates for all ports of a card on one
    SysTick, so this is where one port's status traffic could disturb
    another port's data.
  - `test_break_received.py` -- a break arrives as exactly one 0x00 byte
    (contrast RS422 point-to-point, where it doesn't arrive).

  The fixture must use the harness cables that carry an RI conductor (RTS
  fans out to the far CTS and RI), and RI is always asserted: the older
  premade cables never drive RI, so `test_modem_line_wiring.py` fails on
  every pair with them. DCD can't be told from DSR, nor RI from CTS, because
  each pair shares one output.
- **RS485**: half-duplex only (2-wire), currently wired on this fixture as
  one shared 8-port bus (ttyNT8-ttyNT15, `wiring/ring.toml`, same shape
  fiber ECHO will use). At most one port may transmit at a time -- two
  simultaneous transmitters contend for the same two wires and garble
  each other's data, and the firmware does nothing to arbitrate or detect
  that, so every `RingTestCase` test must serialize writes across *all*
  ports on the bus (see its docstring in `support.py`). Also has an
  optional termination resistor (hard to test without long cable runs)
  and an IRIG/5V alternate mode (same caveat as RS232's) -- not covered
  yet.
- **RS422**: full-duplex (4-wire), same extra modes as RS485 (termination,
  IRIG/5V) -- so e.g. a termination test can be the exact same class
  referenced by both RS485's and RS422's mode manifest, zero duplication.
  Two layouts are covered: point-to-point pairs (`rs422_point_to_point`,
  which reuses the fiber point-to-point tests, plus
  `functional/rs422/test_pair_break_not_transmitted.py`: a break never
  reaches the far port, because `send_break` doesn't raise the `dir` pin,
  see `known_issues/send-break-does-not-drive-dir-or-honor-duration.md`; a
  port left in RS232 mode makes that test fail on every pair) and a
  master/slave bus
  (`rs422`, `wiring/ring.toml`): the LAST port is the master, its TX pair
  feeds every slave's RX, and the slaves' TX pairs are joined into the
  master's RX. A master transmission reaches every slave and not itself; a
  slave's reaches only the master. Two slaves transmitting at once collide
  (no arbitration, same as RS485), but the master and one slave together do
  not. See `RS422BusTestCase` in `support.py`, and run
  `functional/rs422/test_bus_topology.py` first on any freshly wired
  fixture.

Three pieces make that selection possible without duplicating test code or
resorting to filename-prefix conventions that can't express an arbitrary
subset of modes a given test applies to:

1. **`wiring/`** -- one file per physical topology shape (pairs,
   multi-drop ring, ...), each fixture-specific and not committed. The
   topology a test needs determines which base class it subclasses.
2. **`functional/`** -- the actual test code: `common/` for tests valid
   under more than one mode, then one subdirectory per card type
   (`fiber/`, `rs232/`, ...) for tests specific to just that card.
3. **`modes/`** -- one plain Python module per mode, each hardcoding the
   exact list of `TestCase` classes that mode runs and which `wiring/`
   shape it expects. The same class can be listed in more than one mode's
   module with no copy of the test itself.

## Layout

```
tests/embedded/
  peer.py                    port wrapper (pyserial over /dev/ttyNT*)
  support.py                 PairTestCase, RingTestCase, shared helpers
  run_mode.py                 runs one mode's manifest
  requirements.txt            just pyserial
  wiring/
    pairs.example.toml         point-to-point topology, copy to pairs.toml
    ring.example.toml          multi-drop ring topology, copy to ring.toml
  functional/
    common/                    tests valid under more than one mode
      test_loopback_small.py
      test_loopback_bulk.py
      test_line_coding.py
      test_every_supported_baud.py   every rate in the firmware's baud table
                                     (RS485 pairs: functional/rs485/
                                     test_pair_every_supported_baud.py)
      ...
    fiber/                     fiber-specific tests (ECHO's, once written)
    rs232/                     RS232-specific tests (modem lines, CTS flow
                                control incl. mid-stream, open/close,
                                reconfigure, break)
    rs485/                     RS485-specific tests
      test_broadcast.py
      test_back_to_back_senders.py
      ...
    rs422/                     RS422-specific tests (4-wire bus, pair break)
  modes/
    fiber_point_to_point.py     wiring/pairs.toml
    fiber_echo.py               wiring/ring.toml, last port = master
    rs485_point_to_point.py     wiring/pairs.toml, half-duplex 2-wire pairs
    rs485.py                    wiring/ring.toml, one shared 2-wire bus
    rs422_point_to_point.py     wiring/pairs.toml, full-duplex 4-wire pairs
    rs422.py                    wiring/ring.toml, 4-wire master/slave bus,
                                last port = master
    rs232_point_to_point.py     wiring/pairs.toml, RS232 null-modem pairs
```

This whole folder is self-contained (no imports reach back up into
`tests/`), so it can be copied to the target on its own.

## Deploying to the target

Copy the folder over with `scp`:

```sh
scp -r tests/embedded root@172.16.71.92:/root/
```

You'll be prompted for the target's root password interactively.

## One-time setup on the target

```sh
cd /root/embedded
pip3 install -r requirements.txt     # or your distro's pyserial package
cp wiring/pairs.example.toml wiring/pairs.toml   # then edit it, see the comments inside
```

Confirm the kernel driver is loaded and the expected device nodes exist:

```sh
ls /dev/ttyNT*
```

Files under `wiring/` (other than the `*.example.toml` ones) are
fixture-specific, not committed -- same convention as `tests/bench.toml`
for the host suite (see `.gitignore`). Edits made on the target don't make
their way back into this repo automatically; if you want to keep a
fixture's wiring under version control, edit it here and re-`scp` it over.

This fixture's current wiring:
- Fiber point-to-point (`wiring/pairs.example.toml`): two 4-port cards,
  wired card-to-card -- `ttyNT0`-`ttyNT3` are card 1's ports, `ttyNT4`-
  `ttyNT7` are card 2's, paired 0<->4, 1<->5, 2<->6, 3<->7.
- RS485 2-wire (`wiring/ring.example.toml`): all 8 ports, `ttyNT8`-
  `ttyNT15`, wired together on one shared bus.
- RS422 4-wire bus (`wiring/ring.example.toml`, the same file, re-patched):
  the same 8 ports, `ttyNT15` the master and `ttyNT8`-`ttyNT14` slaves.
  The transceivers must be in RS422 mode and the cabling changed to the
  4-wire master/slave layout described above; nothing here can confirm
  that.
- RS232 point-to-point (`wiring/pairs.example.toml`): `ttyNT8`-`ttyNT15` as
  null-modem pairs 8<->12, 9<->13, 10<->14, 11<->15, DB9 with the standard
  PC pinout, transceivers in RS232 mode. The modem-line cabling is RTS to
  the far CTS (and RI), DTR to the far DSR and DCD; see
  `functional/rs232/test_modem_line_wiring.py`.

Switching the fixture between modes means changing the transceiver mode of
every port. One left in the old mode shows up as a failure that is
identical on every pair, not as a single bad port, so check the modes first
when that happens.

## Running tests

Run a whole mode (the normal way):

```sh
cd /root/embedded
python3 run_mode.py fiber_point_to_point -v
```

This prints which `wiring/*.toml` the mode expects and whether that file
exists -- nothing here can confirm the fixture is actually physically
patched that way (there's no electronically-switched transceiver on this
rig the way `tests/transceiver.py`'s BusPirate gives the host suite), so
treat that line as a reminder to double-check, not a guarantee.

Run one file directly while writing/debugging it:

```sh
python3 functional/common/test_loopback_small.py
```

## Why no test asserts a port's own RX is empty

An earlier test (`test_self_echo_suppression.py`, since removed) tried to
prove that a transmitting port's own RX sees *literally zero* bytes of its
own data. For a large payload, `Peer.flush_input()` (tcflush/`TCIFLUSH`)
consistently left a small, fixed-size residue behind -- identical byte
count and content whether a settle delay of 0, 0.5, 1, or 2 seconds was
inserted first, which rules out a timing race. That points at how this
specific kernel/USB-serial driver's throttle/unthrottle machinery
interacts with `TCFLSH` (likely: a port gets throttled once its tty
buffer fills, and flushing that buffer immediately unthrottles and
delivers a small amount of already-received, previously-parked data) --
a property of this host's kernel internals, not the firmware or
transceiver hardware, and not safe to assume is identical on a different
kernel version.

The lesson: don't write a test that needs to prove a transmitting port's
own RX is *exactly* empty on this harness -- it depends on driver/kernel
internals this suite has no reliable way to query. Test the thing that
actually matters instead: whether listeners (which have no flush/throttle
history of their own transmitting to worry about) receive correct,
uncorrupted data. `test_back_to_back_senders.py` and `support.py`'s
`two_sender_round()` do exactly that.

## Adding a new wiring topology

A transceiver mode needs its own `wiring/*.toml` shape whenever its
physical layout isn't "pairs" or "ring" (both already covered). Add the
new file format, a `*.example.toml`, and a matching `TestCase` base class
in `support.py` (follow `PairTestCase`/`RingTestCase`).

## Adding a new mode or test

Add test classes under `functional/common/` (if more than one mode will
use it) or `functional/<card>/` (if specific to one card), subclassing
`support.PairTestCase` or `support.RingTestCase` depending on the
topology it needs. Copy the 2-line `sys.path` header (three `.parent`s
from `functional/<subdir>/test_x.py`, two from `functional/test_x.py`)
from an existing test, and end the file with:

```python
if __name__ == "__main__":
    unittest.main()
```

Then add or update a `modes/<name>.py` manifest: import the exact test
classes that mode should run into `TEST_CASES`, and set `WIRING` to the
`wiring/<name>.toml` shape it expects.

Use `self.each_pair()` / `self.each_port()` with `self.subTest(...)` for
independent per-link checks. For `PairTestCase` tests, every pair is
symmetric -- "near"/"far" is just naming, not a hardware distinction -- so
a test exercising one direction should also be paired with the reverse
direction, rather than assuming one working implies the other does too
(see `test_loopback_bulk.py` for the pattern).

`support.py` has reusable helpers -- `loopback_round_trip`, `tx_one_way`,
`drain` -- read their docstrings before reimplementing something similar.
They're deliberately smaller than `tests/support.py`'s equivalents since
there's no raw-USB packet/status-header format to track here, just plain
byte streams.
