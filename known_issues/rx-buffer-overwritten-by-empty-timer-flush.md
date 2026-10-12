# A received 29-byte RX buffer can be silently overwritten by an empty idle-timer flush

**Severity:** High (data loss, no error visible to the user). Exactly one
RX packet payload (29 bytes) disappears from the middle of a stream. The
overrun bit the firmware sets for it is ignored by the kernel driver, so
nothing is reported.

**Status:** Fix applied, awaiting a long counters-off run to verify. A 5.4
hour run (about 4,500 transfers per port at 9600 baud) with the first part of
the fix had no data loss; it ended in an unrelated USB stall (see "Not part
of this issue"). The second part, the corrected timer table, has only had a
6.5 minute run.

**File:** `src/project/uart/uart.c`: `tim_table[]`, `process_rx()`,
`send_rx()`, `uart_RX_DMA()`, `uart_RX()`, `uart_RX_timer()`.

## Symptom

During a long stream at slow baud, a transfer comes back short by exactly
29 bytes, one RX packet payload, with the data on both sides of the hole
intact. Seen on every port and in both directions at 4800 and 9600 baud, at
roughly 0.3% of 4096-byte transfers (a few per thousand). None in 1200
transfers at 115200.

A logic analyzer on the receiving port showed the missing bytes were
present on the RX pin, so the loss is after the pin. The same symptom
(4067 of 4096) also has another cause, the `dir`-pin drop in
`dir-pin-dropped-mid-transmission.md`. That one shows up as a `dir` drop on
the transmitter and is fixed. This one is on the receiving side.

## How RX works (the parts that matter)

- Each port has two 29-byte buffers, A and B. DMA writes received bytes
  into one of them automatically.
- `process_rx()` is the single place that takes the buffer DMA was filling,
  marks it `RX_NEED_SERVICE`, points DMA at the other buffer, and calls
  `send_rx()` to write it to the USB IN endpoint.
- The IN endpoint holds one packet. Until the host collects it, a new
  `usbd_ep_write_packet()` fails. When it fails, the buffer stays flagged
  `RX_NEED_SERVICE` and is retried from the USB IN-complete callback.
- `process_rx()` has two callers: the DMA-complete ISR (a buffer filled)
  and the idle-timer ISR (no byte received for a while, so flush a partial
  buffer). The timer restarts on every received byte.

## The cause

Two things combined.

**1. The idle timer was three times too short.** `tim_table[]` was computed
for a 24 MHz timer clock. TIM2-TIM5 actually run at 72 MHz (APB1 is 36 MHz,
and the timer clock is doubled when the APB prescaler is not 1). Every
timeout was one third of the designed 3 frames, so it was 1 frame at
1200-57600 baud. At 9600 baud that is 1.04 ms instead of 3.125 ms.

A full-speed stream delivers one character per frame. A 1 frame timeout
therefore expires at the same moment the next character is due, so the timer
fired right behind the DMA-complete interrupt, before the lowest-priority
`uart_RX()` could restart it. Measured at 9600 baud over a 5.4 hour run: an
empty timer call (0 bytes) followed essentially every full buffer, and the
failed IN writes (`write_fail`, about 400k per port) were those empty
header-only packets queued behind the full packet.

**2. `process_rx()` did not protect an unsent buffer.** If the empty timer
call arrived while the full buffer was still unsent:

1. Buffer A fills. The DMA-complete ISR runs `process_rx()`. DMA now points at
   B, A is flagged `RX_NEED_SERVICE`, and the write of A fails because the IN
   endpoint still holds a packet.
2. About 11 us later `process_rx()` runs again from the idle-timer ISR. B has
   received nothing, so it reads 0 bytes.
3. It saw `RX_NEED_SERVICE` still set and carried on anyway. It took the
   buffer DMA was not on (B, 0 bytes) as the one to send and pointed DMA back
   at A.
4. DMA wrote over A, which still held the 29 unsent bytes. They were lost.
   The next packet sent was the empty one, with `ACM_CTRL_OVERRUN` set.

Why 115200 was clean is not measured. It is consistent with the table: the
old timeout there was 2 frames, so it did not line up with the character
interval the same way.

## Evidence

Temporary counters (since removed) were kept per port: bytes DMA'd in, bytes
handed to USB, overwrite events, and a snapshot at each overwrite. Three
losses were caught, each exactly 29 bytes with one overwrite on one port. In
the most complete one the IN endpoint was VALID (holding a packet the host had
not collected), the buffer had been pending 0.011 ms, and it was queued by the
DMA ISR and overwritten by the timer ISR with 0 bytes. The other ports
balanced exactly.

With the table corrected (6.5 minutes, 46 rounds, 9600 baud, all four ports):

| | 1 frame timer | 3 frame timer |
|---|---|---|
| shortest time from last char to timer call | about 0 to 1 ms | 3.126 ms (designed 3.125) |
| timer calls right behind a DMA-complete | about one per buffer | 0 |
| failed IN writes | about 400k per port | 0 |

## The fix

1. `tim_table[]` recomputed for the 72 MHz timer clock, so the timeouts are
   the designed 3, 6 and 12 frames. This is what stops the timer firing behind
   every full buffer. The formula is in the comment above the table.
2. `process_rx()` returns early when `RX_NEED_SERVICE` is set and nothing has
   been received since DMA was last re-armed (`DMA_CNDTR == RX_BUFFER_SIZE`).
   It resumes DMA as it was and retries the send, so the unsent buffer is not
   overwritten. This is a backstop. During the 5.4 hour run it fired 3 to 9
   times per port.

Consequence: partial packets now wait the designed 3 frames before being
flushed, for example about 3.1 ms at 9600 baud and 25 ms at 1200 baud.

## What is not known

- **Whether the loss is completely gone.** The 5.4 hour run had no data loss,
  but it did not use the corrected table, and the corrected table has only had
  a short run. A long counters-off run is needed.
- **Why 115200 was clean.** See above.
- **Whether older-firmware losses have the same cause.** They match in size
  but were not instrumented.
- **A timer flush that carries data while a buffer is pending** still
  overwrites it, and so does a host that stops collecting for longer than a
  buffer period. There is no third buffer. Neither was seen in a normal
  run, but both were seen during the stall below.
- **Whether the header-only packet carries anything the driver needs.** Judged
  unneeded from reading the driver and firmware only, and untested. With the
  corrected table such packets are now rare, so the question matters less.

## Not part of this issue

The 5.4 hour run ended with the host reporting `urb stopped: -32` (a USB
STALL from the device) on both directions of all four ports of the probed card
at once. The old-firmware card was unaffected. The firmware has no stall code,
and the cause is unknown; a logic analyzer connected at the time had also
locked up. The counters at the end showed overwrites on all four ports from
the timer path, which is consistent with the endpoints refusing traffic. It
needs its own entry if it recurs.

## Next steps

1. Run the long stream test at 9600 baud with a counters-off build, with no
   logic analyzer attached. About 0.3% per transfer used to be lost, so a clean
   run of a few thousand transfers is strong evidence.
2. Delete this file once that passes.
