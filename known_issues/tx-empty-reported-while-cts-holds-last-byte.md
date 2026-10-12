# `tcdrain` returns early when a single byte is held behind a low CTS

**Severity:** Low to medium. Only RS232 ports 2 and 3 of each card (the ones
with a hardware CTS pin), only with RTS/CTS flow control on, only while CTS is
low, and only when exactly one byte is waiting.

**Confidence:** Confirmed on hardware, including a debugger read of the
firmware state while the byte was held (see "Measured on the board"). The
reason it needs exactly one byte is read from the source; the two-byte case
was not captured under the debugger.

**Files:**
- `src/project/uart/uart.c`: `tx_empty_delay_ms()` (line 198),
  `schedule_ctrl_update()` (line 237), `sys_tick_handler()` (line 332, sets
  `tx_empty` at 336), `uart_TX_DMA_empty()` (line 764, call at line 796).
- Kernel driver `nt124_tx_empty()` and `nt124_process_status()`
  (0014-USB-serial-add-nt124-usb-to-serial-driver.patch). Not at fault, listed
  because it is the other half of the `tcdrain` path.

## Background

- **Flow control.** The receiver lowers its RTS line to mean "stop sending".
  That line is wired to the sender's CTS pin. With flow control on, the
  sender's USART will not start a new byte while CTS is low; it holds the byte
  until CTS goes high.
- **`tcdrain()`.** Means "block until everything I wrote has left on the
  wire". Programs use it before closing, changing baud, or turning a
  half-duplex line around.
- **How `tcdrain` gets its answer here.** The kernel driver asks the firmware
  whether the port's TX is empty. The firmware says yes once its TX-empty
  countdown reaches zero. That countdown starts when the TX DMA finishes
  handing the data to the USART, and lasts two frame times (17 ms at 1200
  baud, 1 ms at 115200) to cover bytes still in transit.

## What should happen

With CTS low and flow control on, write some bytes and call `tcdrain`. The
bytes cannot leave, so `tcdrain` must stay blocked until CTS goes high and the
bytes have gone out.

## What happens

| Bytes held | `tcdrain` result                                      |
|------------|-------------------------------------------------------|
| 2          | Blocks until CTS rises (correct)                      |
| 32         | Blocks until CTS rises (correct)                      |
| 1          | Returns after about 20 ms at 1200 baud, about 3 ms at 115200, with nothing received at the far end |

Measured on every combination of the gated ports: both cards (pairs 2 and 3),
both directions, 1200 and 115200 baud, 8 of 8 cases failed for one byte. While
`tcdrain` had returned, the receiver had read zero bytes, and the sender's CTS
was confirmed low with flow control on.

## Why it is the firmware

1. **The driver cannot invent "empty".** In `nt124_process_status()` the
   driver sets `tx_empty = true` only when a status header from the firmware
   has the TXEMPTY bit set. In `nt124_tx_empty()` it returns true only from
   that cached flag, or from the byte the firmware returns for `GET_TXEMPTY`
   (0x91). The one other path returning true is a USB control-transfer error,
   which logs `dev_err`, and that does not fit returns of 3 to 20 ms.
2. **The firmware's flag is set by the countdown.** `uart.c` sets `tx_empty`
   true only in `sys_tick_handler()` when `tx_empty_count_down` reaches zero
   (line 336). It clears it when the host sends data (line 614). That is
   what both the status header and `GET_TXEMPTY` report.
3. **The timings match that countdown.** The countdown is 17 ms at 1200 baud
   and 1 ms at 115200 for 8N1. The measured returns are those values plus a
   few milliseconds of SysTick, USB and host latency, and they scale with baud
   the same way.
4. **Only the byte count changes the result.** The same ports, bauds, hold
   and release pass for 2 and 32 bytes. A fault in the setup or the cabling
   would hit every size.
5. **Not a timeout.** `tcdrain` returned in milliseconds, nowhere near the
   2 s write timeout used by the test harness.

## Measured on the board

With a Black Magic Probe attached, one byte was held behind a low CTS at 1200
baud (RTS/CTS on, sender `uarts[2]`) and the state read about a minute after
the write:

| Item                                 | Idle        | Byte held                |
|--------------------------------------|-------------|--------------------------|
| `flowcontrol` / USART CR3            | 0 / 0x0041  | 512 / 0x0241 (CTSE set)  |
| `tx_state`                           | 0 (idle)    | 0 (idle)                 |
| `tx_empty`                           | 1           | 1                        |
| `tx_empty_count_down`                | -1          | -1 (already expired)     |
| TX DMA remaining (CNDTR)             | 0           | 0 (DMA finished)         |
| USART SR TXE (0x80) and TC (0x40)    | both set    | both clear               |

TXE clear means the data register still holds the byte, and TC clear means the
USART has not finished transmitting. The firmware reported idle and empty
anyway, and the state did not change for the rest of the hold. That is
exactly what `GET_TXEMPTY` and the status header report to the driver.

## Why only one byte (from the source; two bytes not captured)

The countdown starts in `uart_TX_DMA_empty()` (line 796) when the DMA
completes. The DMA feeds the USART one byte at a time through its data
register.

- **One byte:** the DMA writes it into the data register and completes at once.
  The countdown starts. The byte is still stuck behind CTS, so the firmware
  reports "empty" with the byte unsent.
- **Two or more bytes:** the second byte cannot be loaded until the first
  leaves the data register, which CTS blocks. The DMA never completes, no
  countdown starts, and `tcdrain` correctly waits.

The comment above `tx_empty_delay_ms()` ("up to two frames still on the wire")
assumes the last byte is already on its way out. A low CTS breaks that.

## Reproduce

1. RS232 port with a hardware CTS (device number 2 or 3 of a card), cabled to
   a peer so the peer's RTS drives this port's CTS.
2. Lower the peer's RTS. Wait for this port's CTS to read low.
3. Turn on `CRTSCTS` on this port.
4. `write()` exactly one byte, then call `tcdrain()` from another thread.
5. Expected: `tcdrain` blocks. Actual: it returns within about 20 ms at 1200
   baud, and the peer has received nothing.
6. Repeat with two bytes: `tcdrain` blocks as expected.

## Impact

- Anything that relies on `tcdrain` after a flow-controlled write can conclude
  the write is finished while its last byte is still held. For example a
  program may close the port or change baud believing it is done.
- The same countdown also drops the `dir` pin (`sys_tick_handler()`). That is
  harmless on RS232 but shows the delay is being used as a stand-in for "the
  USART is finished".
- `close()` with 32 held bytes was measured to wait for CTS correctly. Whether
  it waits with a single held byte has not been measured.

## Next steps

- Fix direction A: start the empty countdown from the USART's
  transmission-complete (TC) flag instead of from DMA completion, so a held
  byte keeps the port busy.
- Fix direction B: keep the DMA-completion start but do not start the
  countdown while CTS is holding the line.
