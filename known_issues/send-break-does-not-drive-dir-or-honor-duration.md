# A requested BREAK never reaches an RS422/RS485 bus, and its duration is ignored

**Severity:** Low (nothing in the current software requests a break, so
nothing has hit it; the gap is that the request silently does nothing useful
on a bus).

**Confidence:** Confirmed in source. Confirmed on a logic analyzer for one
case: an RS422 4-wire slave at 115200 baud -- the break appeared on the
slave's TX line at the transceiver input, was not seen at the master, and
the pair stayed idle. RS485 2-wire and fiber have not been captured; the
same code path applies to them, but whether anything downstream of the
UART differs there is unverified.

**Files:**
- `src/project/usb/usb.c` -- `nt124_send_break_callback()` (around line 338).
- `src/project/uart/uart.c` -- `usart_send_break()` / `usbuart_send_break()`
  (around line 750).

## The code

```c
// usb.c
if (req->wValue == 0xffff)
    usbuart_send_break(uart);
return USBD_REQ_HANDLED;

// uart.c
static void usart_send_break(uint32_t usart) {
    USART_CR1(usart) |= USART_CR1_SBK;
}
```

The kernel driver's `break_ctl` sends `SEND_BREAK` with `wValue = 0xffff`
when a break starts and `wValue = 0` when it ends (so the host side does
carry a start and an end, and a timed `tcsendbreak` becomes start, wait,
end).

## The issue

Two separate gaps in that path:

1. **`dir` is never raised.** The `dir` GPIO is set only in the TX-start
   path (when a packet is picked up and `tx_state` goes to `TX_WORKING`) and
   cleared by SysTick once TX is idle. `usbuart_send_break()` touches
   neither, so on a port where `dir` gates the transceiver's driver
   (RS422 4-wire, RS485 2-wire) the break comes out of the UART's TX pin
   and stops at the disabled transceiver. It never reaches the bus.

2. **The duration is ignored.** The `wValue == 0` end request is accepted
   and does nothing, and the start request only sets `SBK` once. The STM32
   sends one break character per `SBK` write (10 low bits for an 8-bit
   word, then the stop bit), about 87 us at 115200 and 8.3 ms at 1200,
   regardless of how long the host asked for. It is not a continuous
   hold.

A consequence for testing: a test that sends a break and checks what a
receiver on a bus sees (data before and after, nothing in between) passes
whether or not a break was sent, because none is. Such a test only shows
that requesting a break doesn't corrupt or wedge anything.

On the receive side, a break that does arrive is dropped like any framing
error, not reported as a break (see
`received-break-not-distinguished-from-framing-error.md`).

## Next steps

Deferred. First decide whether a break is meant to travel on a bus at all;
if not, document it as unsupported and close this.

If it is, the smaller change is to propagate the single break character:
on break-on, raise `dir`, set `SBK`, and drop `dir` once the character has
gone out (about 11-12 bit times plus margin), by marking the port busy and
using the existing `tx_empty_count_down` / SysTick release so it can't race
with a data packet starting at the same time. Honoring the duration would
need `SBK` re-armed repeatedly (leaving a high stop bit between characters)
or the TX pin taken off the USART and driven low as a GPIO for the
duration, then restored.
