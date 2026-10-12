# Pending RX data silently dropped when the USB device is unconfigured

**Severity:** Medium (silent data loss during a normal, not-uncommon USB
state transition, not an exotic edge case).

**Confidence:** Confirmed.

**File:** `src/project/uart/uart.c`, `send_rx()`.

## The issue

`send_rx()` only attempts delivery inside `if (nt124_get_config())`. When
the device isn't configured -- e.g. between a `SET_CONFIGURATION(0)` and
the host reconfiguring -- that whole block is skipped, but `serviced`
stays at its initial value of `true`, so the unconditional `if
(serviced)` cleanup at the end still runs: it clears `RX_NEED_SERVICE`
and every accumulated line-error flag as though the buffer had been
successfully handed to the host, when in fact nothing was ever sent.
Data that arrives on the wire while the device is briefly unconfigured
vanishes with no trace and no indication to whoever reconfigures the
device afterward.

## Next steps

- Treat "not configured" the same as a failed `usbd_ep_write_packet()`:
  leave `RX_NEED_SERVICE` (and the error flags) set so the pending
  buffer is retried once the device is configured again, and let the
  existing overrun-flagging path in `process_rx()` catch it if it does
  get overwritten before that happens.

## How this was found

Found alongside three other issues (the `baud_index` out-of-bounds read,
the EXTI9 DCD-routing bug, and a matching silent-drop gap in
`send_ctrl_update()`) while building out `tests/functional/` to cover
every reachable firmware code path -- all four were fixed the same day.
