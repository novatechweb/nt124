# The last byte of a TX burst has bit 7 set with 11.5/12-bit frames at slow baud

**Severity:** Medium-High on RS422/RS485 (data corruption with no error
reaching the user; the kernel driver ignores the parity and framing bits the
firmware reports). No effect in modes where the transceiver driver doesn't
depend on `dir`.

**Status:** Fix written (the delay is now computed from the frame instead of
a table), not yet built or run on hardware.

**Confidence:** The pattern in the failures is measured. The mechanism is from
reading the source and arithmetic on the frame time; it has not been confirmed
with a logic analyzer.

**File:** `src/project/uart/uart.c`: `tx_empty_delay_ms()` (was the
`tx_empty_delay[]` table), `schedule_ctrl_update()`, `sys_tick_handler()`,
`uart_TX_DMA_empty()`.

## Symptom

`test_slow_baud_frame_formats_both_directions` at 1200 baud fails for two
frame formats, 8E2 (`parity=e stopbits=2`) and 8O with 1.5 stop bits
(`parity=o stopbits=1.5`). The data arrives with the right length and one
byte wrong: bit 7 is set where it should be clear (`09` read as `89`, `1c` as
`9c`, `60` as `e0`, `56` as `d6`, `61` as `e1`). In the one run captured
(RS422 point-to-point, 4 pairs, all on the current firmware) there were 13
failing subtests. Other baud rates and frame formats in the same test passed.

Every wrong byte is the last byte of a transmit burst. The offsets are 28,
86, 260 and 347, which are `29 * N - 1`, and 599, the end of the 600-byte
transfer. The echo leg sends back each received 29-byte RX packet as its own
burst, so each echoed burst ends with one wrong byte, some of the time.
Bits 0 to 6 are always intact.

## The issue

`uart_TX_DMA_empty()` arms a countdown when the last byte is loaded into the
USART data register. The byte has not been sent yet, and the one before it
may still be shifting out, so up to two frames are still on the wire.
`sys_tick_handler()` lowers `dir` (the transceiver driver enable) when the
countdown reaches 0, between N and N+1 ms after it was armed.

The countdown came from `tx_empty_delay[]`, indexed by baud only and sized
for two 10-bit (8N1) frames. At 1200 baud that is 17 ms. A 12-bit frame
needs 20 ms for two frames, so `dir` dropped about 7 ms into the last frame,
which is around when bit 7 is sent. With the driver off the line reads high,
so bit 7, the parity bit and the stop bits all read as 1. Bits 0 to 6 had
already gone out.

An 11-bit frame (for example 8E1 or 8N2) is cut later, in the parity or stop
bits, where the test does not look. Whether those formats are corrupted at
the wire level was not checked.

This is the same class of problem as item 3 in
`dir-pin-dropped-mid-transmission.md`. That entry sized the table for 8N1
and noted that longer frames were not covered.

## Fix

The countdown is computed from the current frame:

```
frame_bits = 1 (start) + dev->bits + stop bits   (1.5 counted as 2)
delay_ms   = ceil(2 * frame_bits * 1000 / baud)
```

`dev->bits` is the USART word length with parity already included (8 for
8N1, 9 for 8E2), so there is no separate parity term. For 8N1 this returns
exactly the old table values at all 11 baud rates. For 8E2 at 1200 baud it
returns 20 ms instead of 17. The cost is that `dir` and the TX-empty
notification stay up a few ms longer on longer frames.

## What is not known

- **Whether it fixes it.** Not run on hardware yet. The check is
  `test_slow_baud_frame_formats` at 1200 baud: no wrong bytes, on both legs.
- **Whether the mechanism is exactly this.** Consistent with the offsets and
  the arithmetic, not captured. A logic analyzer capture of `dir` against the
  TX line at the end of an 8E2 burst would confirm it.
- **Other bauds with long frames.** The formula covers them, but only 1200
  baud was exercised.
- **Whether the cut also happens when the burst is followed immediately by
  another.** The countdown is cancelled when TX restarts, so it should not.

## Next steps

1. Build and run `test_slow_baud_frame_formats` at 1200 baud with the new
   firmware.
2. If it passes, delete this file and update the "not changed" note in
   `dir-pin-dropped-mid-transmission.md`.
