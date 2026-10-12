# Every SET_LINE_CODING call emits a spurious idle-frame byte, even redundant resends

**Severity:** Low-medium (one spurious `0xFF` byte prepended to the next
transmission, on every single `SET_LINE_CODING` call -- including ones
that change nothing).

**Confidence:** Confirmed via GDB: the firmware's own TX DMA buffer was
verified byte-for-byte correct on every sampled transfer, including ones
known to have glitched on the wire (ruling out the buffer-fill path); the
trigger was deterministic (100% reproducible immediately after
`SET_LINE_CODING`) and completely unaffected by adding a 100ms settling
delay, pointing at the USART re-enable itself.

**File:** `src/project/uart/uart.c`, `set_uart_parameters()` /
`usbuart_set_line_coding()`.

## The issue

`set_uart_parameters()` disables then re-enables the USART (`UE` 0->1)
with `TE` already set. Per the STM32 reference manual, that sends an
idle frame -- a full byte-period at the line's idle/mark state -- as the
first thing back out once re-enabled. A receiver whose UART syncs onto
that reads it as a spurious `0xFF` byte prepended to whatever real data
is sent next.

This firmware calls `set_uart_parameters()` unconditionally on every
`SET_LINE_CODING` request, with no check for whether anything actually
changed -- so a host (or a test harness) that defensively re-sends the
same line coding it's already using triggers the exact same glitch as a
genuine change, for no reason.

## Next steps

- In `usbuart_set_line_coding()`, compute the requested baud/stopbits/
  parity/bits into locals first and return early -- skipping the whole
  reconfigure -- when they already match the current configuration. A
  genuine change still goes through the full reconfigure and still
  costs one idle frame (not avoidable given the STM32 behavior), but a
  redundant resend no longer re-triggers it.
