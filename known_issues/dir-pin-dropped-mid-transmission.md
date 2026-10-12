# `dir` (transmit-enable) pin can be dropped while TX is still sending

**Severity:** High on RS422/RS485 (corrupts or loses transmitted data on
the wire with no error reported anywhere). No effect in modes where the
transceiver driver doesn't depend on `dir`.

**Status:** Fixed in source (two changes, below). Verified on hardware at
1200 baud RS422 point-to-point with a logic analyzer; the other baud rates
use the same rule but have not been captured.

**Confidence:** All three mechanisms identified from source and matched
against logic-analyzer captures. Reverting only the
`usbuart_usb_out_cb()` change (keeping the longer 1200-baud delay) brought
occasional `dir` drops back; the delay change alone removed the frequent
stop-bit pulses.

**File:** `src/project/uart/uart.c`, the interaction between
`usbuart_usb_out_cb()` (around line 612), `uart_TX_DMA_empty()` (around
line 798), `sys_tick_handler()` (around line 330) and `tx_empty_delay[]`
(around line 187).

## Symptom

During a long, continuous stream (seen at 1200 baud on RS422
point-to-point, a constant `0x13` fill echoed back by the far port), the
receiving side intermittently gets:

- every byte from some point onward misread with the same wrong value
  (e.g. `0x13` read back as `0xa2`), i.e. the receiver has lost frame sync
  and is decoding a bit-shifted stream; and/or
- fewer bytes than were sent (e.g. 4067 of 4096: exactly 29 missing).

A logic analyzer on the transmitting port shows:

- The MCU's USART TX pin never stops: no gap longer than the idle bits
  within a normal frame. TX never actually goes idle.
- The port's `dir` pin nevertheless drops low dozens of times during the
  transfer (55 times in one ~34 s capture), for anywhere from ~9 us to
  ~241 ms.
- Every drop starts at the same point within a byte (~329 us after a TX
  edge), and the drops fall on 29-byte boundaries, i.e. on TX buffer
  hand-offs (each buffer here is one 29-byte packet).
- With `dir` low the RS422 driver is disabled and the line floats to
  idle/mark. A short drop that lands on bits that are already 1 is
  invisible; one that lands on a start bit or 0 bits clips them and the
  receiver resyncs on the wrong edge, giving the persistent shifted
  misread. The ~241 ms drop is exactly one 29-byte buffer
  (29 x 8.333 ms) going out with the driver disabled, which is where
  the 29 missing bytes went.

The receiving port's own `dir` stays solidly high throughout, because its
TX is fed by one continuous write and never hits a buffer-boundary idle
moment.

## The code

`dir` is only touched in three places: `gpio_set()` in
`usbuart_usb_out_cb()`, `gpio_clear()` in `sys_tick_handler()`, and
`gpio_clear()` in `set_uart_parameters()` (only on an actual line-coding
change, which doesn't happen here). The bug is in how the first two
interact.

When a TX DMA buffer finishes and the next one hasn't been queued yet,
`uart_TX_DMA_empty()` goes idle and arms the TX-empty countdown:

```c
} else {
	dev->tx_num_to_send = 0;
	dev->tx_state = TX_IDLE;

	schedule_ctrl_update(dev, true);   /* tx_empty_count_down = 16 at 1200 */
}
```

This fires when the last byte has been moved into the USART data
register, not when it has left the wire, so up to ~2 bytes are still
shifting out at this point.

When the next USB OUT packet arrives, `usbuart_usb_out_cb()` restarts TX:

```c
if ((uart->tx_state != TX_WORKING) && (len)) {
	gpio_set(uart->hardware->dir.port, uart->hardware->dir.pin);
	uart->tx_empty = false;
	...
	uart->tx_state = TX_WORKING;
	usart_enable_tx_dma(uart->hardware->usart);
	dma_enable_channel(uart->hardware->tx.dma, uart->hardware->tx.channel);
}
```

It never cancels the countdown armed above, and it raises `dir` before
setting `TX_WORKING`.

`sys_tick_handler()` (1 ms tick, highest interrupt priority) drops `dir`
whenever the countdown is at 0 and the port looks idle:

```c
if (uarts[i].tx_empty_count_down == 0) {
	if (uarts[i].tx_state == TX_IDLE) {
		gpio_clear(uarts[i].hardware->dir.port, uarts[i].hardware->dir.pin);
		uarts[i].tx_empty = true;
	}
	if (send_ctrl_update(&uarts[i], true))
		update_sent = true;
}
```

The countdown only returns to -1 once `send_ctrl_update()` actually gets
the status packet out. If the IN endpoint is busy, which it is most of
the time on a port that is also receiving a stream, the count sits at 0
and this check repeats every millisecond.

## The issue

Three separate paths drop `dir` while data is still going out. The first
two are fixed by the `usbuart_usb_out_cb()` change, the third by the
`tx_empty_delay[]` change:

1. **Stale countdown, short drops (~9 us to ~1.6 ms).** A buffer
   boundary arms the countdown. TX resumes a moment later but the
   countdown keeps running, reaches 0 16 ms later, and stays at 0 while
   the status write keeps failing. At a later buffer boundary the port
   is briefly `TX_IDLE` again (last byte still shifting out, next packet
   not yet arrived). If a SysTick lands in that window, `dir` is cleared
   mid-byte. The next OUT packet's `gpio_set()` raises it again, so the
   drop lasts only until that packet arrives.

2. **Race in `usbuart_usb_out_cb()`, whole-buffer drop (~241 ms at
   1200 baud).** SysTick can preempt `usbuart_usb_out_cb()` after
   `gpio_set(dir)` but before `tx_state = TX_WORKING`. It still sees
   `TX_IDLE` and clears `dir`. `usbuart_usb_out_cb()` then carries on and
   starts the DMA anyway. The whole buffer goes out with the driver
   disabled, and `dir` isn't raised again until the next idle-to-working
   transition one buffer later. It also wrongly sets `tx_empty = true`
   while a transfer is in progress.

3. **`tx_empty_delay[]` shorter than the last frame (short pulses in
   the last stop bit).** `uart_TX_DMA_empty()` arms the countdown when the
   last byte is loaded into the USART data register, with up to two frames
   (that byte plus the one shifting out) still on the wire. The SysTick
   check fires between N and N+1 ms after arming for a count of N, so the
   count has to be at least two frame times. At 1200 baud it was 16 ms
   against 16.67 ms needed, so in roughly two thirds of buffer boundaries
   `dir` dropped inside the last stop bit. If the next USB packet arrived
   just after that, `dir` came back up 15 us to ~400 us later: a short
   pulse in the stop bit with TX otherwise contiguous. The same shortfall
   existed at 2400 to 19200 baud (see the table below). The comment above
   the table already said "rounded up", but the values were rounded down.

The first two need the countdown to be at 0 while traffic is flowing,
which only happens because restarting TX doesn't cancel it. This is why
the problem needs a long, continuous stream whose packets arrive just in
time (TX goes idle very briefly at every packet boundary), and is most
visible at slow bauds, where each boundary's in-flight byte, and
therefore the vulnerable window, is longest.

## Fix

### 1. `usbuart_usb_out_cb()`

Cancel the pending countdown and mark TX busy, atomically, before raising
`dir`:

```c
if ((uart->tx_state != TX_WORKING) && (len)) {
	CM_ATOMIC_BLOCK() {
		uart->tx_empty_count_down = -1;
		uart->tx_state = TX_WORKING;
		uart->tx_empty = false;
		gpio_set(uart->hardware->dir.port, uart->hardware->dir.pin);
		disable_systick_if_unused();
	}
	/* ...DMA setup unchanged, minus the later tx_state = TX_WORKING... */
}
```

Setting `TX_WORKING` earlier is safe: the TX DMA IRQ is already disabled
for the whole of `usbuart_usb_out_cb()`, and SysTick only reads
`tx_state` to decide whether to drop `dir`. At the genuine end of a
transfer, `uart_TX_DMA_empty()` still sets `TX_IDLE` and arms the
countdown, so `dir` still drops after real idle time as before.

### 2. `tx_empty_delay[]`

Each count is now at least two 10-bit (8N1) frame times, rounded up to the
next millisecond:

| baud | 2 frames (ms) | was | now |
|---|---|---|---|
| 1200 | 16.67 | 16 | 17 |
| 2400 | 8.33 | 8 | 9 |
| 4800 | 4.17 | 4 | 5 |
| 9600 | 2.08 | 2 | 3 |
| 14400 | 1.39 | 1 | 2 |
| 19200 | 1.04 | 1 | 2 |
| 28800 and up | <=0.69 | 1 | 1 |

The table is indexed by baud only. With 11- or 12-bit frames (parity,
1.5 or 2 stop bits) two frames take longer and these counts are still too
short, for example 20 ms needed at 1200 baud with 12-bit frames, where the
last byte came back with bit 7 set. The table has since been replaced by
`tx_empty_delay_ms()`, which computes the delay from the frame (identical to
this table for 8N1). Verified at 1200 baud with 8E2 and 8O1.5 frames.

## Observations from the verification captures

- With a continuous sender, `dir` stays high for the whole stream. The
  only drops are the real gaps between round trips (tens of ms). A sender
  port showed no short drops at all.
- A port that echoes what it receives (store-and-forward, same baud both
  directions) has no slack: any host-side jitter relaying a chunk leaves
  its TX idle for a few ms, and `dir` then drops after the countdown, as
  designed. At 9600 baud about half the echo port's drops were this kind
  (TX idle through the whole drop, none mid-frame). Not a firmware
  defect; a deeper host-side queue avoids it.
- Every `dir` fall puts a 0.3 to 0.5 us low pulse on the paired port's RX
  line (never on a rise, and TX itself doesn't change). It is far below a
  bit time at these bauds, but a logic-analyzer async decoder can treat it
  as a start bit and misdecode the next frame when the idle gap is
  shorter than about one frame. Apart from this pulse the receive line
  matches the transmitted data edge for edge. Whether the USART ignores
  it was not checked.

## Next steps

Capture the 2400, 4800 and 9600 baud streams with `dir` on the logic
analyzer and confirm the transmitting port's `dir` no longer pulses in the
last stop bit, then delete this file.
