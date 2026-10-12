# Control-line/TX-empty status notification silently dropped after 50 retries

**Severity:** Low-medium (a transient USB stall can permanently lose a
status update the host was waiting on).

**Confidence:** Confirmed inconsistency in the code.

**File:** `src/project/uart/uart.c`, `send_ctrl_update()` /
`ctrl_update_retries`.

## The issue

`send_ctrl_update()` gives up after 50 consecutive failed attempts to
write the 2-byte control-line/TX-empty status packet, then calls
`raw_ctrl_update_sent()` anyway -- marking the notification as delivered
even though it never actually reached the host. Unlike RX data, there's
no fixed-size buffer at risk here that retrying would overwrite (the
reply is always recomputed live from current state on each attempt), so
capping the retries at all serves no purpose except occasionally
dropping a real status change (a CTS/DSR/DCD/RI edge, or a TX-empty
transition) with no indication to the host and no further attempt to
resend it.

## Next steps

- Remove the retry cap and the now-unused `ctrl_update_retries` field --
  just keep attempting the write every tick until it actually succeeds.

## How this was found

Found alongside three other issues (the `baud_index` out-of-bounds read,
the EXTI9 DCD-routing bug, and a matching silent-drop gap in
`send_rx()`) while building out `tests/functional/` to cover every
reachable firmware code path -- all four were fixed the same day.
