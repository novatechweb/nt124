# nt124 soak test

A single program that sends pseudo-random data over wired nt124 port pairs
and keeps going until it sees an error, so it can be left running for days.
It is separate from `tests/embedded/` and does not use `run_mode.py`. Run it
on the target machine, through the kernel driver's `/dev/ttyNT*` nodes.

```
pip install pyserial
cp soak.example.toml soak.toml      # edit the mode, options and pairs
python3 -u soak.py soak.toml 2>&1 | tee soak.log
```

It stops on the first error, prints what happened and the seed, and exits
with status 1. Ctrl-C stops it cleanly with status 0. Progress is printed
every `progress_interval` seconds.

On an error it also dumps every thread's stack, then, if stdin is a terminal,
waits for Enter before exiting so the ports stay as they were and the board can
be inspected. `kill -USR1 <pid>` dumps the thread stacks of a running soak.

Run it on an otherwise idle machine. Under heavy host load the firmware can
drop received data (see
`known_issues/rx-data-lost-when-host-collects-in-packets-late.md`), and the
soak will report that as a gap in the stream.

## What it sends

Each pair carries two streams, one per direction. Each stream keeps picking
a random profile and a random length of time (5 to 60 s) to stay in it:

| Profile | Message size | Pause after each message |
|---|---|---|
| large burst | 2048 to 8192 bytes | none |
| medium | 64 to 512 bytes | up to 50 ms |
| small | 2 to 8 bytes | up to 20 ms |
| single byte | 1 byte | up to 20 ms |

Baud and frame format stay fixed for the whole run. Every write is at most
512 bytes, because a long write that blocks behind a stalled line runs into
the 2 s write timeout.

## How errors are found

The data comes from a seeded generator, so the receiver produces the same
sequence and compares every byte in order, with no memory growth over a long
run. An error is any of:

- a byte that differs from the expected one
- more bytes received than were sent
- bytes that never arrive (nothing received for `stall_timeout`)
- a sender that makes no progress for that long (a write, `tcdrain` or
  handshake that hangs)
- a handshake line that doesn't follow within 5 s
- any exception

Start-up checks run first: test bytes in each direction and, with the
handshake, each modem line reaching the far end. They exist so a run doesn't
start on bad cabling or a port left in the wrong transceiver mode.

## Modes

The mode only limits which options are allowed.

| mode | duplex | handshake |
|---|---|---|
| rs232 | full or half | optional |
| rs422 | full or half | no |
| rs485 | half only | no |
| fiber | full or half | no |

The fiber ring (ECHO) is not supported.

Half duplex runs one direction at a time per pair: a phase, then wait until
everything sent has arrived, then pick a direction again.

## The handshake (rs232 only)

Hardware RTS/CTS flow control stays off and the modem lines are used as
plain signals. Before each message the sender raises RTS and waits for the
far end's answer; the far end raises DTR when it sees CTS. The sender then
sends, drains, checks the answer is still up, drops RTS and waits for the
answer to drop. Each direction uses its own line pair (RTS to the far CTS,
DTR to the far DSR), so full duplex works with it. It works on all ports,
including ports 0 and 1 of a card, which have no hardware CTS gating.
