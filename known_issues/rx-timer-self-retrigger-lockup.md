# uart_RX_timer() can self-retrigger forever, permanently locking up a port's RX

**Severity:** Critical (confirmed live lockup -- the affected port stops
receiving entirely, and the whole board stops responding to USB, needing
a power cycle to recover).

**Confidence:** Confirmed live via GDB/SWD over the Black Magic Probe,
caught mid-storm with a decoded backtrace pinned inside `send_rx()`
called from this exact ISR, and reproduced deliberately in well under a
minute by starving the USB IN endpoint.

**File:** `src/project/uart/uart.c`, `uart_RX_timer()` / `send_rx()`.

## Confirmed live on hardware

While testing port 2 (`uarts[2]`, UART3, USB port index 2) with a script
that wrote to it in a tight loop without ever draining its USB IN
endpoint, the whole board stopped responding -- every port, both control
and bulk transfers, all timing out, while `lsusb` still showed the device
enumerated. Attaching GDB over the Black Magic Probe (without resetting)
caught this backtrace:

```
#0  usbd_ep_write_packet (...) at ../../usb/usb.c:149
#1  send_rx (dev=0x20000494 <uarts+352>) at src/project/uart/uart.c:809
#2  <signal handler called>
#3  usb_task () at src/project/usb/usb.c:465
#4  main (...) at src/project/main.c:18
```

Decoded: `xpsr = 0x100002e` -> IPSR = 46 -> exception 46 = IRQ30 = TIM4,
which `platform_uart.c` assigns to UART3's idle-gap timer. `dev =
<uarts+352>` = offset 352 into `uarts[]` = index 2 (352 / 176-byte
`struct uart_t`) = `uarts[2]` = UART3. Both independently confirm this is
UART3's **timer** ISR specifically -- the idle-gap-timer path, not the
DMA-buffer-full path.

To rule out catching a single, momentary, in-progress call, the probe was
reattached 4 more times with real 8-second gaps between each attempt --
over 25+ seconds of elapsed time, every single sample landed somewhere
inside `process_rx()`/`send_rx()` for the same `uarts[2]`, with
`usb_task()` appearing only as the *interrupted* frame every time, never
once actually executing. The board did not self-recover; only a physical
power cycle cleared it (attaching and detaching GDB resumes the core,
putting it right back into the same loop).

## The mechanism

`uart_RX_DMA()` clears its own trigger flag (`DMA_TCIF`) itself,
unconditionally, before it ever calls `process_rx()`:

```c
if (dma_get_interrupt_flag(dev->hardware->rx.dma, dev->hardware->rx.channel, DMA_TCIF)) {
    dma_clear_interrupt_flags(...DMA_TCIF);   // cleared no matter what happens next
    process_rx(dev);
}
```

So by the time `send_rx()` re-enables `rx.dma_irqn` at the bottom, there
is nothing pending -- safe regardless of whether the send to the host
succeeded.

`uart_RX_timer()` does **not** do the equivalent for itself:

```c
inline static void uart_RX_timer(struct uart_t *dev) {
    dma_disable_channel(...);
    nvic_disable_irq(rx.dma_irqn);
    nvic_disable_irq(irqn);
    nvic_disable_irq(timer_irqn);
    process_rx(dev);   // -> send_rx()
}
```

It masks the NVIC line but never clears `TIM_SR_UIF` (the timer's own
pending-interrupt flag) or disables `TIM_DIER_UIE` (its interrupt
enable) itself -- that's delegated entirely to `send_rx()`'s success
path:

```c
if (serviced) {
    timer_clear_flag(dev->hardware->timer, TIM_SR_UIF);
    timer_disable_irq(dev->hardware->timer, TIM_DIER_UIE);
    dev->rx_state &= ~RX_NEED_SERVICE;
}
...
nvic_enable_irq(dev->hardware->timer_irqn);   // unconditional
nvic_enable_irq(dev->hardware->rx.dma_irqn);  // unconditional
nvic_enable_irq(dev->hardware->irqn);         // unconditional
```

If the host isn't draining the IN endpoint at the exact moment the
idle-gap timer fires (a slow or momentarily stalled host),
`usbd_ep_write_packet()` fails, `serviced` stays `false`, and
`TIM_SR_UIF`/`TIM_DIER_UIE` are never touched -- while all three NVIC
lines are still re-enabled *unconditionally* on the way out, regardless
of `serviced`. The timer interrupt immediately re-fires the instant
`timer_irqn` is re-enabled (tail-chained, no thread-mode instructions in
between): `uart_RX_timer()` re-enters, disables DMA/masks IRQs,
`process_rx()` re-arms DMA on the other buffer, `send_rx()` tries the
write again -- and if the host still hasn't drained the endpoint, it
fails again, re-enables again, re-enters again. A tight, self-sustaining
loop, permanent until reset.

## Why nothing else can break the loop

This storm runs at `IRQ_PRI_UART_TIM` (priority 3), which is *higher*
priority than the UART's own RXNE/error interrupt (`IRQ_PRI_UART`,
priority 5) and higher than everything in thread mode (where
`usb_task()`'s `usbd_poll()` loop runs). Two things could in principle
break the loop -- a genuine newly-received character (whose ISR calls
`timer_clear_flag`) or `usbd_poll()` actually getting to run so the host
can drain the endpoint and let a future write succeed -- and the storm
itself, by monopolizing the core at a priority both of those need to
preempt it, denies either one any CPU time at all. It is permanent until
an external reset.

## Why this surfaced only rarely in the field, not immediately

This specific storm only ignites when the **idle-timer path** (not the
buffer-full/DMA path) hits a failed write -- i.e. the line happens to go
quiet right as the USB IN endpoint is still busy with a previous,
undrained packet. That's a narrow timing coincidence dependent on
host-side latency and traffic bursts, so a board can run fine for a long
time before ever hitting it once -- and then never recover. Deliberately
starving the host side (writing in a tight loop without draining the IN
endpoint at all) reproduces it in well under a minute instead, since
that removes the coincidence requirement entirely.

## Next steps

Move the flag-clear/IRQ-disable into `uart_RX_timer()` itself,
unconditional on entry, matching `uart_RX_DMA()`'s existing pattern:

```c
inline static void uart_RX_timer(struct uart_t *dev) {
    dma_disable_channel(dev->hardware->rx.dma, dev->hardware->rx.channel);
    nvic_disable_irq(dev->hardware->rx.dma_irqn);
    nvic_disable_irq(dev->hardware->irqn);
    nvic_disable_irq(dev->hardware->timer_irqn);
    timer_clear_flag(dev->hardware->timer, TIM_SR_UIF);
    timer_disable_irq(dev->hardware->timer, TIM_DIER_UIE);
    process_rx(dev);
}
```

and drop `timer_clear_flag()`/`timer_disable_irq()` out of `send_rx()`'s
`if (serviced)` block entirely -- leave only `dev->rx_state &=
~RX_NEED_SERVICE;` there, since that's the one thing that actually needs
to wait for a successful send (it drives the legitimate retry via
`usbuart_usb_in_cbN` once the host resumes draining).
