"""Long-running soak test for the nt124 firmware: sends pseudo-random data
over wired port pairs until something goes wrong, then stops and reports.

Run on the target machine (see README.md and soak.example.toml):

    python3 -u soak.py soak.toml 2>&1 | tee soak.log

It runs until the first error or Ctrl-C. Exit status is 1 on an error and 0
when stopped with Ctrl-C.

Every wired pair carries two streams, one per direction. A stream's data is
generated from a seed, so the receiving side regenerates it and checks every
byte in order without keeping anything in memory. An error is a wrong byte,
more bytes than were sent, bytes that never arrive, a sender that stops
making progress, a handshake line that doesn't follow, or any exception.
"""
from __future__ import annotations

import argparse
import faulthandler
import os
import random
import signal
import sys
import threading
import time
import tomllib
import traceback
from dataclasses import dataclass
from pathlib import Path

from port import Port

CHUNK = 512  # each write() stays short, see README
BLOCK = 4096  # size of one generated block of the data stream
HANDSHAKE_TIMEOUT = 5.0
PHASE_SECONDS = (5.0, 60.0)
POLL = 0.002

# name: ((min, max) message bytes, (min, max) pause after each message)
PROFILES = {
    "large burst": ((2048, 8192), (0.0, 0.0)),
    "medium": ((64, 512), (0.0, 0.05)),
    "small": ((2, 8), (0.0, 0.02)),
    "single byte": ((1, 1), (0.0, 0.02)),
}
_MAX_MESSAGE = max(sizes[1] for sizes, _ in PROFILES.values())

# mode: (allowed duplex settings, whether the modem-line handshake exists)
MODES = {
    "rs232": (("full", "half"), True),
    "rs422": (("full", "half"), False),
    "rs485": (("half",), False),
    "fiber": (("full", "half"), False),
}


@dataclass
class Config:
    mode: str
    duplex: str
    handshake: bool
    baud: int
    databits: int
    parity: str
    stopbits: float
    seed: int
    stall_timeout: float
    progress_interval: float
    pairs: list[tuple[str, str]]


def load_config(path: Path) -> Config:
    data = tomllib.loads(path.read_text())
    pairs = [(p["a"], p["b"]) for p in data.pop("pair", [])]
    mode = data.pop("mode", None)
    if mode not in MODES:
        sys.exit(f"{path}: mode must be one of {', '.join(MODES)}")
    allowed, has_handshake = MODES[mode]
    cfg = Config(
        mode=mode,
        duplex=data.pop("duplex", allowed[0]),
        handshake=data.pop("handshake", False),
        baud=data.pop("baud", 115200),
        databits=data.pop("databits", 8),
        parity=data.pop("parity", "n"),
        stopbits=data.pop("stopbits", 1.0),
        seed=data.pop("seed", int(time.time())),
        stall_timeout=data.pop("stall_timeout", 30.0),
        progress_interval=data.pop("progress_interval", 60.0),
        pairs=pairs,
    )
    if data:
        sys.exit(f"{path}: unknown setting(s): {', '.join(data)}")
    if cfg.duplex not in allowed:
        sys.exit(f"{path}: mode {mode} supports duplex {' or '.join(allowed)}, "
                 f"not {cfg.duplex!r}")
    if cfg.handshake and not has_handshake:
        sys.exit(f"{path}: the handshake needs modem lines, only mode rs232 has them")
    if cfg.parity not in ("n", "o", "e") or cfg.stopbits not in (1.0, 1.5, 2.0):
        sys.exit(f"{path}: parity must be n, o or e and stopbits 1, 1.5 or 2")
    if not pairs:
        sys.exit(f"{path}: no [[pair]] entries")
    paths = [p for pair in pairs for p in pair]
    if len(set(paths)) != len(paths):
        sys.exit(f"{path}: a device appears in more than one pair")
    return cfg


class Run:
    """State shared by every thread: the stop flag and the first failure."""

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.stop = threading.Event()
        self.failure: str | None = None
        self.beats: dict[str, float] = {}
        self.started = time.monotonic()
        self._lock = threading.Lock()
        # The longest a healthy message can take to leave the wire.
        self.stall_limit = (cfg.stall_timeout
                            + _MAX_MESSAGE * 12 / cfg.baud)

    def fail(self, message: str) -> None:
        with self._lock:
            if self.failure is None:
                self.failure = message
        self.stop.set()

    def beat(self, who: str) -> None:
        self.beats[who] = time.monotonic()


class Generator:
    """Endless pseudo-random byte stream; take(n) is independent of how the
    stream is split up, so sender and receiver can chunk it differently."""

    def __init__(self, seed: str):
        self._seed = seed
        self._block = 0
        self._buf = b""

    def take(self, n: int) -> bytes:
        out = bytearray()
        while len(out) < n:
            if not self._buf:
                self._buf = random.Random(f"{self._seed}/{self._block}").randbytes(BLOCK)
                self._block += 1
            k = min(n - len(out), len(self._buf))
            out += self._buf[:k]
            self._buf = self._buf[k:]
        return bytes(out)


class Stream:
    """One direction of one pair: `tx` sends, `rx` checks what arrives."""

    def __init__(self, run: Run, name: str, tx: Port, rx: Port, worker: str):
        self.run = run
        self.name = name
        self.tx = tx
        self.rx = rx
        self.worker = worker
        seed = f"{run.cfg.seed}/{name}"
        self._tx_data = Generator(seed)
        self._rx_data = Generator(seed)
        self.sent = 0  # counted before the write, so received never leads it
        self.received = 0
        self.messages = 0
        self.handshakes = 0
        self.profile = "idle"

    # -- receiving --------------------------------------------------------
    def check(self, data: bytes) -> None:
        want = self._rx_data.take(len(data))
        if data != want:
            i = next(i for i in range(len(data)) if data[i] != want[i])
            lo, hi = max(0, i - 8), i + 8
            self.run.fail(
                f"{self.name}: byte {self.received + i} was 0x{data[i]:02x}, "
                f"expected 0x{want[i]:02x} (got {data[lo:hi].hex(' ')}, "
                f"expected {want[lo:hi].hex(' ')})")
            return
        self.received += len(data)
        if self.received > self.sent:
            self.run.fail(f"{self.name}: received {self.received} bytes but "
                          f"only {self.sent} were sent")

    # -- sending ----------------------------------------------------------
    def _wait_line(self, read, want: bool, what: str) -> bool:
        deadline = time.monotonic() + HANDSHAKE_TIMEOUT
        while read() != want:
            if self.run.stop.is_set():
                return False
            if time.monotonic() > deadline:
                self.run.fail(f"{self.name}: {what} did not go "
                              f"{'high' if want else 'low'} within "
                              f"{HANDSHAKE_TIMEOUT:.0f} s "
                              f"(far CTS {self.rx.cts}, DSR {self.tx.dsr})")
                return False
            time.sleep(POLL)
        return True

    def send_message(self, data: bytes) -> bool:
        handshake = self.run.cfg.handshake
        if handshake:
            self.tx.set_rts(True)
            if not self._wait_line(lambda: self.tx.dsr, True, "far end ready (DSR)"):
                return False
        self.sent += len(data)
        for i in range(0, len(data), CHUNK):
            self.tx.write(data[i:i + CHUNK])
            self.run.beat(self.worker)
        self.tx.drain()
        if handshake:
            if not self.tx.dsr:
                self.run.fail(f"{self.name}: far end ready (DSR) dropped "
                              f"while the message was going out "
                              f"(far CTS {self.rx.cts}, DSR {self.tx.dsr})")
                return False
            self.tx.set_rts(False)
            if not self._wait_line(lambda: self.tx.dsr, False, "far end ready (DSR)"):
                return False
            self.handshakes += 1
        self.messages += 1
        return True

    def run_phase(self, rng: random.Random) -> None:
        """Send in one randomly chosen profile for a random length of time."""
        self.profile = rng.choice(list(PROFILES))
        sizes, pauses = PROFILES[self.profile]
        end = time.monotonic() + rng.uniform(*PHASE_SECONDS)
        while time.monotonic() < end and not self.run.stop.is_set():
            if not self.send_message(self._tx_data.take(rng.randint(*sizes))):
                return
            pause = rng.uniform(*pauses)
            if pause:
                time.sleep(pause)
            self.run.beat(self.worker)
        self.profile = "idle"


# -- threads --------------------------------------------------------------
def guarded(run: Run, name: str, fn, *args) -> None:
    try:
        fn(*args)
    except Exception:
        run.fail(f"{name}: {traceback.format_exc()}")


def reader(run: Run, stream: Stream) -> None:
    while not run.stop.is_set():
        data = stream.rx.read_available()
        if data:
            stream.check(data)


def mirror(run: Run, stream: Stream) -> None:
    """The receiving end of the handshake: DTR follows the CTS the sender's
    RTS drives."""
    state = False
    while not run.stop.is_set():
        want = stream.rx.cts
        if want != state:
            stream.rx.set_dtr(want)
            state = want
        time.sleep(POLL)


def full_duplex_worker(run: Run, stream: Stream) -> None:
    rng = random.Random(f"{run.cfg.seed}/{stream.name}/plan")
    while not run.stop.is_set():
        stream.run_phase(rng)


def half_duplex_worker(run: Run, who: str, streams: list[Stream]) -> None:
    """One direction at a time: a phase, then wait until everything sent has
    arrived before letting the other side talk."""
    rng = random.Random(f"{run.cfg.seed}/{who}/plan")
    while not run.stop.is_set():
        rng.choice(streams).run_phase(rng)
        while not run.stop.is_set() and any(s.sent != s.received for s in streams):
            run.beat(who)
            time.sleep(0.01)


# -- watching -------------------------------------------------------------
def watch(run: Run, streams: list[Stream], seen: dict[str, tuple[int, float]]) -> None:
    now = time.monotonic()
    for s in streams:
        last_received, since = seen[s.name]
        if s.sent == s.received or s.received != last_received:
            seen[s.name] = (s.received, now)
        elif now - since > run.stall_limit:
            run.fail(f"{s.name}: {s.sent - s.received} of {s.sent} bytes sent "
                     f"never arrived (nothing received for {now - since:.0f} s)")
    for who, t in run.beats.items():
        if now - t > run.stall_limit:
            run.fail(f"{who}: no progress for {now - t:.0f} s "
                     f"(stuck in a write, tcdrain or handshake)")


def hms(seconds: float) -> str:
    s = int(seconds)
    return f"{s // 3600}:{s % 3600 // 60:02d}:{s % 60:02d}"


def report(run: Run, streams: list[Stream]) -> None:
    print(f"[{hms(time.monotonic() - run.started)}]")
    for s in streams:
        extra = f"  handshakes {s.handshakes}" if run.cfg.handshake else ""
        print(f"  {s.name:<22} {s.profile:<12} sent {s.sent:>14,}  "
              f"received {s.received:>14,}  messages {s.messages:>9,}{extra}")
    sys.stdout.flush()


# -- start-up checks --------------------------------------------------------
def settle(read, want: bool, timeout: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout
    while read() != want:
        if time.monotonic() > deadline:
            return False
        time.sleep(POLL)
    return True


def preflight(cfg: Config, ports: dict[str, Port]) -> None:
    """Prove each direction carries data, and with the handshake that each
    line reaches the far end, before a long run starts on bad wiring."""
    probe = bytes(range(16))
    for a, b in cfg.pairs:
        for tx, rx in ((ports[a], ports[b]), (ports[b], ports[a])):
            where = f"{tx.device_path} -> {rx.device_path}"
            rx.flush_input()
            tx.write(probe)
            tx.drain()
            if rx.read_payload(len(probe)) != probe:
                sys.exit(f"preflight {where}: test bytes didn't arrive intact; "
                         f"check the cabling, the baud/frame and each port's "
                         f"transceiver mode")
            rx.flush_input()
            if cfg.handshake:
                for value in (True, False):
                    tx.set_rts(value)
                    rx.set_dtr(value)
                    if not settle(lambda: rx.cts, value):
                        sys.exit(f"preflight {where}: RTS {'set' if value else 'cleared'} "
                                 f"never reached the far CTS")
                    if not settle(lambda: tx.dsr, value):
                        sys.exit(f"preflight {where}: far DTR {'set' if value else 'cleared'} "
                                 f"never reached DSR")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("config", type=Path, help="see soak.example.toml")
    cfg = load_config(parser.parse_args().config)

    run = Run(cfg)
    faulthandler.register(signal.SIGUSR1, all_threads=True)  # kill -USR1 <pid>
    write_timeout = max(2.0, 2 * CHUNK * 11 / cfg.baud + 2.0)
    ports = {p: Port(p) for pair in cfg.pairs for p in pair}
    for port in ports.values():
        try:
            port.open(cfg.baud, cfg.databits, cfg.parity, cfg.stopbits, write_timeout)
        except Exception as e:
            sys.exit(f"cannot open {port.device_path}: {e}")
        # Handshake lines start low; otherwise the far end is shown ready.
        port.set_rts(not cfg.handshake)
        port.set_dtr(not cfg.handshake)
    preflight(cfg, ports)
    for port in ports.values():
        port.set_rts(not cfg.handshake)
        port.set_dtr(not cfg.handshake)
        port.flush_input()

    streams: list[Stream] = []
    threads: list[threading.Thread] = []

    def start(name: str, fn, *args) -> None:
        t = threading.Thread(target=guarded, args=(run, name, fn, *args),
                             name=name, daemon=True)
        threads.append(t)
        t.start()

    for n, (a, b) in enumerate(cfg.pairs):
        who = f"pair {n}"
        pair_streams = []
        for tx, rx in ((a, b), (b, a)):
            name = f"{Path(tx).name}>{Path(rx).name}"
            worker = who if cfg.duplex == "half" else name
            pair_streams.append(Stream(run, name, ports[tx], ports[rx], worker))
        streams += pair_streams
        if cfg.duplex == "half":
            run.beat(who)
            start(who, half_duplex_worker, run, who, pair_streams)
        else:
            for s in pair_streams:
                run.beat(s.worker)
                start(s.worker, full_duplex_worker, run, s)
        for s in pair_streams:
            start(f"{s.name} reader", reader, run, s)
            if cfg.handshake:
                start(f"{s.name} handshake", mirror, run, s)

    print(f"soak: mode {cfg.mode}, {cfg.duplex} duplex, "
          f"handshake {'on' if cfg.handshake else 'off'}, {cfg.baud} baud "
          f"{cfg.databits}{cfg.parity.upper()}{cfg.stopbits:g}, seed {cfg.seed}, "
          f"{len(cfg.pairs)} pair(s); running until an error or Ctrl-C")
    sys.stdout.flush()

    seen = {s.name: (0, time.monotonic()) for s in streams}
    next_report = time.monotonic() + cfg.progress_interval
    try:
        while not run.stop.wait(1.0):
            watch(run, streams, seen)
            if time.monotonic() >= next_report:
                report(run, streams)
                next_report += cfg.progress_interval
    except KeyboardInterrupt:
        run.stop.set()

    print()
    report(run, streams)
    if run.failure:
        print(f"FAILED after {hms(time.monotonic() - run.started)}, "
              f"seed {cfg.seed}:\n{run.failure}")
        # Shows which call each thread is blocked in (write, tcdrain, ioctl).
        print("\nthread stacks at the failure:")
        sys.stdout.flush()
        faulthandler.dump_traceback(file=sys.stdout, all_threads=True)
        if sys.stdin.isatty():
            # Exiting closes the ports; keep them as they are for a debugger.
            sys.stdout.flush()
            input("\nPorts left as they are; press Enter to exit.")
    else:
        print("stopped by the user with no errors")
    sys.stdout.flush()
    # A thread stuck in tcdrain would block a normal exit.
    os._exit(1 if run.failure else 0)


if __name__ == "__main__":
    main()
