# RX idle timer picks the wrong `tim_table[]` column for some frame formats

**Severity:** Low. A partial RX packet is flushed to the host one frame
time early or late (2.5 ms at 1200 baud, much less at higher bauds). No
data is lost or corrupted.

**Confidence:** The mismatch is confirmed by reading the code and tracing
each format by hand. One case (8E2 at 1200 baud) was also measured on
hardware: the flush came 27.9 ms after the last byte left the wire, where
the 12-bit column gives 30.0 ms and the 11-bit column 27.5 ms. The other
formats below are predictions from the code, not measurements.

**File:** `src/project/uart/uart.c`, the column selection in
`set_uart_parameters()` (lines 376-391) and how `usbuart_set_line_coding()`
sets `dev->bits` (lines 677-688).

## The problem

`tim_table[]` has three columns: the idle timeout for 10-, 11- and 12-bit
frames. `set_uart_parameters()` picks the column from `dev->bits`, the
parity and the stop bits, treating `bits` as the number of data bits
("8 data bits with parity and 2 stop bits is 12 bits").

But `dev->bits` is the USART word length (8 or 9), which already includes
the parity bit. It is passed straight to `usart_set_databits()`, which only
clears or sets the M bit; libopencm3 documents that the last bit of the
word is the parity bit when parity is on. `usbuart_set_line_coding()`
stores 8 for 7 data bits (with or without parity), 9 for 8 data bits with
parity, and 8 for 8 data bits without parity.

So the real frame is `1 + dev->bits + stop` (1.5 stop bits counted as 2),
which is what `tx_empty_delay_ms()` already uses. The column selection uses
a different count, and for formats with parity the two disagree:

| format | `dev->bits` | real frame | column used |
|---|---|---|---|
| 8N1 | 8 | 10 | 10 (correct) |
| 8E1 | 9 | 11 | 11 (correct) |
| 8N2 | 8 | 11 | 11 (correct) |
| 8E2 | 9 | 12 | 11 (one too short) |
| 8O1.5 | 9 | 12 | 11 (one too short) |
| 7E1, 7O1 | 8 | 10 | 11 (one too long) |
| 7E2 | 8 | 11 | 12 (one too long) |

The second 12-bit condition (`bits == 9`, no parity) can never be true,
because `usbuart_set_line_coding()` never stores 9 without parity.

## Fix

Pick the column from the same frame length `tx_empty_delay_ms()` uses:
10 for `1 + bits + stop` of 10, 11 for 11, 12 for 12, with 1.5 stop bits
counted as 2. A shared helper for the frame length would keep the two
places from drifting apart again.

## Not known

- Only 8E2 at 1200 baud has been measured. The other rows are from the
  code.
- Whether the old selection was intentional. It is consistent with `bits`
  meaning data bits, which is not how it is stored.
- Whether the flush time is observable by any real host application; at
  1200 baud it is a 2.5 ms difference.
