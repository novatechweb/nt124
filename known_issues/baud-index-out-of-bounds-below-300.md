# `baud_index` can go out of bounds for a SET_LINE_CODING below the slowest table entry

**Severity:** Medium-high (an out-of-bounds array read, using `-1` as an
index, reachable from a USB host request).

**Confidence:** Confirmed.

**File:** `src/project/uart/uart.c`, `set_uart_parameters()`.

## The issue

The baud-lookup loop only matches when `dev->baud >= baud_list[index]`
while scanning from the fastest entry down to the slowest, with no
handling for a requested baud below the slowest table entry (300 at the
time this was found). For such a request, the loop runs off the bottom
and exits with `index == -1`. That value is then stored in
`dev->baud_index` and later used, unchecked, to index `ctrl_delay[]`/
`tx_empty_delay[]` -- an out-of-bounds read reachable simply by sending
`SET_LINE_CODING` with a sufficiently low baud rate.

## Next steps

- Floor any requested baud below the slowest table entry to that
  slowest entry, the same way an in-between value already floors to its
  next-lower neighbor, instead of leaving `index`/`baud_index` at `-1`.

## How this was found

Found alongside three other issues (the EXTI9 DCD-routing bug and two
separate silent-data-loss gaps in `send_rx()`/`send_ctrl_update()`) while
building out `tests/functional/` to cover every reachable firmware code
path -- all four were fixed the same day.
