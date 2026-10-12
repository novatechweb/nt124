# uart_RX()'s error path has three independent bugs, found and fixed together

**Severity:** High overall (one confirmed severe-data-loss bug, one
confirmed silent single-byte-loss bug, one unconfirmed-but-well-understood
race).

**Confidence:** Mixed per bug -- see each section below.

**File:** `src/project/uart/uart.c`, `uart_RX()` (the plain USART ISR for
RXNE/error flags).

## The normal flow this is supposed to follow

`uart_RX()` runs at `IRQ_PRI_UART` (priority 5), the *lowest* priority of
the RX-related interrupts on a given port -- lower than `uart_RX_DMA()`
(`IRQ_PRI_UART_RX_DMA`, priority 2) and `uart_RX_timer()`
(`IRQ_PRI_UART_TIM`, priority 3). That means it's the one most likely to
get preempted mid-execution by either of the other two. `dev->rx_state`
(a bitfield: `RX_NEED_SERVICE`, `RX_P_ERROR`, `RX_F_ERROR`, `RX_N_ERROR`,
`RX_OR_ERROR`) is read and written from all three contexts. Everywhere
else this file protects a field shared across these contexts, it does so
by disabling the relevant NVIC lines first (see `send_rx()`,
`uart_RX_DMA()`, `uart_RX_timer()`) -- this is exactly the pattern whose
absence caused other already-fixed lockup/misrouting bugs this session.

## Bug 1: unguarded `rx_state` read-modify-write in the error branch

**Confidence:** Medium (mechanism concretely identified; not reproduced
on the bench -- needs a real line error landing at an unlucky moment
relative to DMA/timer activity).

Unlike the rest of this file, `uart_RX()`'s error branch does its
`dev->rx_state |= RX_x_ERROR;` updates with no NVIC guard at all. Each is
a plain read-modify-write (load, or, store) with no atomicity. Since
`uart_RX_DMA()` runs at higher priority and also read-modify-writes the
same field (via `process_rx()`), it can preempt `uart_RX()` between the
load and the store, and whichever side's store lands last silently
overwrites the other's -- a line error that should have been flagged to
the host can vanish, or `process_rx()`'s own state update can get
clobbered instead.

## Bug 2: the idle-gap timer never gets reset on error bytes

**Confidence:** Confirmed on hardware. Streaming 8192 bytes with
deliberately mismatched parity (every byte a real USART parity error)
reproducibly lost 85-93% of the data, breaking down right at the first
RX DMA buffer boundary and continuing from a shifted offset afterward.
40 isolated single-buffer trials with a full settle between each showed
0 failures -- this specifically needs sustained, back-to-back buffer
fills under errors to surface, not an isolated error.

The idle-gap timer that flushes a trailing partial RX buffer to the host
was only ever reset on error-*free* bytes. A sustained run of real USART
errors left it permanently disarmed, so the tail end of such a stream was
never flushed. Confirmed via direct hardware register inspection:
`DMA_CNDTR` stopped moving after the point the timer should have fired
and flushed the buffer, consistent with the timer never re-arming once
errors started.

**A wrong theory was investigated first, worth recording:** the original
hypothesis for this exact symptom was that `uart_RX()`'s manual
`usart_recv()` read (done to clear the error flag) was racing against
DMA's own read of `USART_DR` for the same byte -- the idea being that if
the CPU's read "won," DMA's internal counter would never decrement for
that byte, silently shifting every later byte in the buffer out of
alignment. That theory was **wrong**. Once the timer-reset fix below was
applied, the severe data loss disappeared entirely -- it traced back to
this timer bug (combined with a separate, already-accepted test/
flow-control limitation), not a DMA/CPU register race. No such race
exists; `usart_recv()`'s manual read in the error branch is unrelated to
this symptom and is independently confirmed necessary for a different
reason (see Bug 3 below).

## Bug 3: manually clearing RXNE can silently steal a newer byte

**Confidence:** Confirmed via a Total Phase Beagle USB 480 hardware
capture that pinpointed a lost byte between two RX IN packets, neither
carrying an error flag. Confirmed fixed via 510+ consecutive clean runs
across both single-port and multi-port perturbation scenarios, against a
consistent failure rate before the fix.

`uart_RX()`'s good-byte branch unconditionally wrote 0 to
`USART_SR_RXNE`, intended to clear the flag for the byte that triggered
this ISR entry. But `uart_RX()` runs at the lowest NVIC priority of any
UART-related interrupt here and can be delayed by any of the others. If
it ran late enough that a *newer* byte had already arrived and raised
RXNE again before DMA picked it up, that write cleared the newer byte's
flag instead -- with nothing left to tell DMA a byte was waiting. The
byte was then silently overwritten with no error flag ever raised: a
single missing byte, no trace, intermittent, worse under concurrent
multi-port activity (roughly 1-in-10 to 1-in-20 reproduction rate under
the port-isolation perturbation test).

## Next steps

1. Guard `uart_RX()`'s error-branch `rx_state` updates against
   `timer_irqn`/`rx.dma_irqn` preemption, the same pattern already used
   elsewhere in this file. (`irqn` itself doesn't need disabling --
   a same-priority interrupt can't preempt a handler already running at
   that priority.)
2. Mirror the good-byte branch's idle-gap-timer rearm sequence into the
   error branch too, so a sustained run of errors doesn't leave the
   timer permanently disarmed.
3. Remove the manual `USART_SR_RXNE` clear from the good-byte branch
   entirely -- DMA's own read of `USART_DR` already clears it, and doing
   it manually here is what creates the byte-stealing race.
4. Once 1-3 land, the timer-rearm sequence ends up duplicated almost
   verbatim between the error and good-byte branches (the only
   branch-specific step left in the good-byte case was the RXNE clear
   just removed) -- worth hoisting the shared restart out after the
   `if`/`else` rather than leaving it duplicated, and narrowing the
   `rx.dma_irqn` disable/enable in step 1 to just the `rx_state` writes
   it actually protects (it doesn't need to bracket the timer restart,
   which doesn't touch `rx_state`).
5. Before removing the `usart_recv()` read in the error branch as
   possibly redundant with DMA's own `USART_DR` read -- don't. Confirm
   via an A/B test (ISR-entry counting against
   `test_RS232_parity_error_injection.py`'s 100%-mismatched-parity
   stream) first: removing it drops per-byte parity-error detection
   from 8192/8192 to 4096/8192 -- exactly half -- because DMA's read
   evidently doesn't reliably satisfy the SR-then-DR clear sequence
   STM32 error flags need here. (Data integrity and per-*packet*
   flagging still happened to pass with it removed -- that test only
   checks each packet has *a* flag, not that every byte did -- so this
   needs the stricter per-byte ISR-entry count to actually catch.)
6. After steps 1-4 land, double-check with the same A/B counting setup
   that hoisting the timer restart and narrowing the `rx.dma_irqn`
   guard didn't introduce a self-retrigger storm (the same failure
   class as the separately-fixed `uart_RX_timer()` lockup elsewhere in
   this file): confirmed clean -- ISR entry counts matched actual byte
   counts exactly in every configuration tested, no runaway re-entry.
