# 300 baud silently overflows the USART's 16-bit BRR register

**Severity:** Medium (produces a completely wrong, unannounced actual bit
rate -- consistent data corruption, not an edge case).

**Confidence:** Confirmed by direct measurement.

**File:** `src/project/uart/uart.c` (`baud_list[]`/`tim_table[]`/
`tx_empty_delay[]`/`ctrl_delay[]`, the 300 baud entry).

## How this was found

Confirmed with a clean, isolated round trip outside any test framework:
1200/2400/4800/9600 baud all round-trip a small pattern perfectly; a
plain `SET_LINE_CODING(300)` followed by writing 8 bytes reliably
returned only 1-2 garbage bytes at the peer. The first hypothesis --
`tim_table[0]`, the 300-baud row of the RX idle-gap-timer PSC/CNT table
-- was wrong and was ruled out directly: that table only affects when a
receive buffer gets flushed, not the actual bit rate on the wire, and
the corruption showed up on **TX** too, which that table has no bearing
on at all. That ruled out the RX-timing path and pointed at the actual
bit-rate generation instead.

## The issue

libopencm3's `usart_set_baudrate()` computes `USART_BRR` as a plain
clock/baud divide, with no bounds checking against the register's actual
16-bit width. At 300 baud this needs `BRR=240000` (USART1 @ 72MHz APB2)
or `BRR=120000` (USART2/3/UART4 @ 36MHz APB1) -- both massively overflow
16 bits, and the hardware silently latches only the low 16 bits,
producing a real but completely wrong actual bit rate instead of an
error. Confirmed: requesting 300 baud on USART1 actually configures
~1659 baud. Any host or device talking to this port at a true 300 baud
would see consistent framing corruption, not a rejected request.

The minimum baud actually representable with 16 bits of resolution is
`clock/65535` -- ~1099 baud at 72MHz (USART1) and ~549 baud at 36MHz
(USART2/3/UART4) -- so 300 baud is unreachable on *every* port given
this board's clock setup, not just some of them. 1200 baud and up all
fit within 16 bits on every port here.

## Next steps

- Remove 300 from `baud_list[]`/`tim_table[]`/`tx_empty_delay[]`/
  `ctrl_delay[]` so a request for it (or anything below the next
  entry) floors to 1200 instead, via the same flooring mechanism
  needed for the related `baud_index` out-of-bounds issue.
