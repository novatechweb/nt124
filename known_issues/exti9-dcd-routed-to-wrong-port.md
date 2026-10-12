# EXTI9 DCD interrupt scheduled on the wrong port

**Severity:** Medium (wrong/missing control-line status reporting,
affecting two of the four ports).

**Confidence:** Confirmed; already flagged by the code's own TODO
comment.

**File:** `src/project/uart/uart.c`, `exti9_5_isr()`.

## The issue

`exti9_5_isr()` correctly detects UART4's DCD edge via `EXTI9`, but
schedules the resulting control-line-state update on `uarts[1]` (UART2,
ACM "Port4") instead of `uarts[3]` (UART4, ACM "Port2") -- the port the
edge actually belongs to. The practical effect: UART4's own DCD changes
are never reported to its own port's status header at all, while UART2
receives a spurious, unrelated status update every time UART4's DCD
toggles.

## Next steps

- Route `EXTI9`'s DCD edge to `uarts[3]` (UART4/ACM Port2), not
  `uarts[1]`.

## How this was found

Found alongside three other issues (the `baud_index` out-of-bounds read
and two separate silent-data-loss gaps in `send_rx()`/
`send_ctrl_update()`) while building out `tests/functional/` to cover
every reachable firmware code path -- all four were fixed the same day.
