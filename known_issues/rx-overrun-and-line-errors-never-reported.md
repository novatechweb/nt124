# RX overrun isn't detected, and line errors are never reported to the host at all

**Severity:** High (silent data loss with zero indication to the host).

**Confidence:** Confirmed.

**File:** `src/project/uart/uart.c`, `process_rx()` / `send_rx()`.

## The issue

Two related gaps, found together:

1. `process_rx()` unconditionally overwrites `dev->num_read`/
   `dev->rx_dma_index` on every call, even when `RX_NEED_SERVICE` is
   still set because `send_rx()` hasn't managed to deliver the previous
   buffer yet. DMA has already moved on to the other buffer regardless
   of whether that previous send succeeded, and with only 2 physical
   `rx_buffer[]` slots, a third buffer's worth of data arriving before
   the first is delivered silently overwrites it -- lost with no trace.
   (This doesn't by itself prevent the loss -- that needs real flow
   control, i.e. RTS back-pressure, which end devices on this board
   don't honor anyway -- but losing data with literally no record of it
   happening is strictly worse than losing it with a flag set.)

2. Separately: `dev->rx_state`'s line-error bits (`RX_P_ERROR`/
   `RX_F_ERROR`/`RX_N_ERROR`/set on real USART parity/framing/noise
   errors in `uart_RX()`) were already being set correctly, but were
   never actually included in any packet sent to the host, anywhere in
   the existing code. A genuine parity or framing error on the wire
   produced no observable signal to the host at all.

## Next steps

- Have `process_rx()` also set `RX_OR_ERROR` when it's about to
  overwrite a still-pending buffer -- reusing the same bit `uart_RX()`
  already sets for the USART's own hardware overrun (`USART_SR_ORE`, a
  1-byte shift-register overrun), not a new one. From the host's
  perspective both are the same observable fact ("overrun happened,
  data lost"), so sharing the bit is deliberate, not an oversight.
- Have `send_rx()` surface `RX_F_ERROR`/`RX_P_ERROR`/`RX_OR_ERROR` as
  `ACM_CTRL_FRAMING`/`PARITY`/`OVERRUN` in the 2-byte status header (no
  `ACM_CTRL_*` bit exists for noise errors), clearing all of them
  alongside `RX_NEED_SERVICE` once a packet carrying them is actually
  delivered. This is necessarily a sticky flag, not a log: it can only
  say "at least one overrun happened before this packet," not how many
  times or which bytes were lost.

## Why detection, not prevention

Detecting the overrun doesn't prevent it -- only real flow control could
do that. A full design for firmware-driven RTS back-pressure was worked
out as a follow-on: track the host's *requested* RTS state
(`usbuart_set_control_line_state()`) separately from an autonomous
firmware override, asserted on the first failed `send_rx()` and released
on the next successful one, with the read-decide-write guarded against a
real thread-mode/ISR race. No hardware or register conflict was found
(this firmware never enables `RTSE`, so the RTS pin is safe to drive as
plain GPIO) -- but it was ultimately **not implemented**, because the
actual end devices this board talks to over its serial ports don't honor
RTS/CTS flow control at all. Firmware toggling RTS autonomously would
have had no effect on them -- added complexity and a real concurrency
surface for a mechanism the hardware in the field can't act on. RTS/CTS
stays 100% host-driven. That makes the detect-and-report fix the final,
accepted mitigation here, not an interim one: data loss under sustained
backpressure is permanent, expected behavior on this firmware, and this
fix's job is only to make sure that loss is never silent.

## Follow-up needed outside this repo (not yet started)

Discovered while implementing the fix: the Linux kernel driver
(`0014-USB-serial-add-nt124-usb-to-serial-driver.patch`) defines
`NT124_CTRL_FRAMING`/`PARITY`/`OVERRUN` but never actually checks them --
its status-handling function only acts on the DCD and TX-empty bits, and
the RX data path hands received bytes to the tty layer with the plain,
no-error-flag variant of the insert call rather than the one that can
carry a `TTY_OVERRUN`/`TTY_FRAME`/`TTY_PARITY` flag. So even with this
firmware-side fix in place, an overrun is currently silently dropped by
the driver before it can reach `dmesg` or any application reading the
device node. Needs a driver-side change to actually close the loop --
separate codebase/build/test process from this firmware, not yet
started.
