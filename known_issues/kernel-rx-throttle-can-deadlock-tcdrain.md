# An un-drained port's kernel RX throttle can permanently deadlock tcdrain()

**Severity:** High. The hang is indefinite (`tcdrain()`/`wait_until_sent()`
have no timeout) and the trigger -- a port's received data not being read
promptly by userspace -- is a normal, legitimate thing to happen, not a
misuse of the API. Any application that writes to one nt124 port while not
actively reading another (e.g. a bystander on a shared RS485/multi-drop
bus, or simply a slow consumer) can hit this.

**Confidence:** Confirmed on hardware, not just a theory. Live firmware
`UART_TRACE` data (captured over a Black Magic Probe while the hang was
reproduced) showed one port's trace ring buffer consisting entirely of
~280,000 consecutive hits of the same line, with nothing else ever
following it -- i.e. the firmware retrying every SysTick tick, forever,
never once succeeding. A direct experiment then confirmed the trigger: a
plain `read()` on the stuck port from an unrelated process immediately
unblocked the hang. Both the firmware and kernel-driver source below were
read directly to confirm the mechanism this session, not inferred from the
symptom alone.

**Files:**
- `src/project/uart/uart.c` -- `send_ctrl_update()` (line 291-323) and
  `send_rx()` (line 837-910) both write to the same per-port bulk IN
  endpoint via `usbd_ep_write_packet()` (lines 306 and 881). The stuck
  trace point was line 295, the first line inside `send_ctrl_update()`.
- `src/project/usb/usb.c` -- `nt124_get_txempty_callback()` (line 315-336),
  the vendor `GET_TXEMPTY` control-request handler. Answers synchronously
  from live state (`usbuart_get_txempty()`), over endpoint 0 -- confirmed
  independent of any bulk endpoint's state.
- `0014-USB-serial-add-nt124-usb-to-serial-driver.patch` (kernel driver,
  not yet upstreamed into a tracked source tree in this repo) --
  `nt124_tx_empty()` (line 438-491), `nt124_process_read_urb()` /
  `nt124_process_status()` (line 207-254), and the stock
  `.throttle = usb_serial_generic_throttle` / `.unthrottle =
  usb_serial_generic_unthrottle` wiring (line 547-548).

## The mechanism

1. **One physical pipe carries two logically different things.** Each
   port's single bulk IN endpoint carries both real RX data (with a 2-byte
   modem-status header prefixed, see `send_rx()`) and bare status-only
   notifications with no payload, whenever a control line or TX-empty
   state changes with nothing else to report alongside it
   (`send_ctrl_update()`). There is no separate notification channel --
   standard CDC-ACM avoids exactly this by giving notifications their own
   interrupt endpoint; nt124 does not (see "Why Option 3 isn't feasible"
   below for why).

2. **The host throttles that same endpoint based on nothing the firmware
   knows about.** The kernel driver uses the stock
   `usb_serial_generic_throttle`/`unthrottle` unmodified. If userspace
   doesn't drain a port's tty receive buffer fast enough, Linux stops
   submitting new read URBs for it -- a purely host-side, per-port
   decision the firmware has no visibility into.

3. **Once throttled, the device's queued packet is stuck forever.**
   `usbd_ep_write_packet()` only fails ("busy") when a previously-written
   packet is still sitting in the endpoint's single-packet hardware
   buffer, uncollected. Once throttled, the host never issues another IN
   token for that endpoint, so that packet is permanently stuck, and every
   later write to it -- real RX data or a bare status update -- fails the
   same way, forever.

4. **The driver's `tx_empty()` has an optimization that turns this into an
   unbounded hang.** `nt124_tx_empty()` only *actively polls* the firmware
   (via the `GET_TXEMPTY` vendor control request, over endpoint 0 -- a
   separate pipe, confirmed immune to any bulk endpoint's throttle state)
   the first time it's called while its cached `tx_empty` flag is still
   `true`. If that poll reports "not empty yet," the flag is set `false`
   and, per the comment at patch line 445-448, the driver deliberately
   stops polling to "prevent a considerable amount of bus traffic" --
   every subsequent call takes a fast-path early return that just trusts
   an eventual *unsolicited* bulk-IN status packet to flip the flag back.
   That is exactly the pipe step 3 just jammed. `tcdrain()`/
   `wait_until_sent()` loops on `tx_empty()`, which has now latched into a
   mode with no fallback and no timeout.

5. **Confirmed experimentally.** A plain `read()` on the stuck port from a
   separate process drained its tty buffer, the kernel's generic
   unthrottle fired, read URBs resumed, the backlog was collected, and the
   hang cleared immediately.

## Why this is structural, not a one-off

This isn't specific to the RS485 test rig that surfaced it. Any time a
port sits un-drained long enough -- a shared/broadcast bus topology, or
simply an application that reads one port less eagerly than another -- the
bulk pipe can jam, and once it does, `tx_empty()`'s traffic-saving
optimization has no bound. The test suite's workaround (continuous
per-port background draining, see `tests/embedded/support.py`'s
`RingTestCase`) avoids the trigger condition entirely on that rig, but
does not touch the underlying defect, and isn't something a real
application/customer can be expected to replicate.

## Fix options

**Option 1 -- bound the `tx_empty()` fast path (driver-only, smallest
change).** Make it re-poll via the `GET_TXEMPTY` control request after a
timeout instead of trusting the bulk notification forever, or drop the
optimization and always poll via control request. The control endpoint is
confirmed immune to bulk-endpoint throttle, so this directly breaks the
hang. Ships as a kernel driver update alone -- no firmware reflash needed
on fielded units. Doesn't stop the RX data loss on a throttled port (but
that's already a known, reported condition via `RX_OR_ERROR`, not a new
problem introduced by this fix), and adds back some of the control-pipe
traffic the optimization was written to avoid.

**Option 2 -- never throttle nt124 ports (driver-only).** Override
`.throttle`/`.unthrottle` to no-ops so read URBs always stay in flight; an
un-drained port just overflows its tty flip buffer and silently drops
excess data (standard, already-safe Linux tty behavior when a flip buffer
is full). Removes the enabling condition entirely rather than bounding the
symptom. Driver-only, conceptually simpler than Option 1, but wants
validation that nothing else relies on throttle to cap memory/CPU use
under sustained load from an unread port.

**Option 3 -- separate the status-notification channel from the data
channel at the USB protocol level (firmware + driver).** The textbook
"actually correct" fix: give each port its own interrupt IN endpoint for
control-line/TX-empty notifications, like standard CDC-ACM's SerialState
mechanism, so it is structurally never subject to the bulk data pipe's
throttle. **Not practical on this hardware as a per-port addition --
confirmed by reading the actual endpoint/memory allocation, not assumed:**

- The STM32F103's "Basic USB" peripheral has a hard, fixed limit of 8
  endpoint slots (EP0-EP7) -- confirmed via libopencm3's
  `st_usbfs_endpoints_reset()` (`src/libopencm3/lib/stm32/common/st_usbfs_core.c:129`,
  `for (i = 1; i < 8; i++)`) and the endpoint buffer descriptor table
  layout, which only has 8 entries. This is silicon, not configurable.
- This firmware already uses 5 of those 8: EP0 (control) plus EP1/3/5/7,
  one per port, each already doing double duty as both bulk OUT and bulk
  IN (confirmed via `src/project/usb/usb.h`'s `ACM0..3_ENDPOINT` = 1,3,5,7
  and the `usbd_ep_setup()` calls in `src/project/usb/usb.c:371-392`).
  That leaves only **3 free endpoint numbers** (EP2, EP4, EP6) -- one
  short of the 4 a standard per-port notification endpoint would need.
- Separately, the same peripheral has a fixed 512-byte packet-buffer SRAM
  (PMA) shared by every active endpoint's buffers -- standard for this
  STM32F1 peripheral family. Confirmed structurally from this firmware's
  own allocation: 64 bytes reserved for the buffer descriptor table
  (`USBD_PM_TOP = 0x40`, `src/libopencm3/lib/stm32/common/st_usbfs_core.h:33`),
  128 bytes for EP0's control TX+RX buffers (`2 * bMaxPacketSize0`, 64
  each), and 64 bytes per port (32+32 for bulk OUT+IN,
  `CDCACM_PACKET_SIZE`) for all 4 ports = 256 bytes. Total: 448 of 512
  bytes already committed, leaving only 64 bytes free -- enough for maybe
  one small interrupt endpoint, nowhere near four.

  Both constraints have to be satisfied together, and the endpoint-number
  limit is the harder blocker: even if payload sizes were shrunk to fit
  the remaining 64 bytes of PMA, there still aren't 4 free endpoint
  numbers for 4 independent per-port notification pipes.

  A single endpoint shared across all 4 ports (one small interrupt
  endpoint, with a port index multiplexed into the notification payload)
  would fit the remaining endpoint-number and PMA budget, but that is a
  materially different, larger redesign than "add a standard CDC
  notification endpoint" -- it needs a new wire protocol for the shared
  channel and matching demux logic in both firmware and the kernel driver,
  not just a descriptor addition. Worth considering if this is ever
  revisited, but it's a different scope of effort than Options 1/2, and
  like any protocol change requires reflashing every fielded unit together
  with a matching driver update.

## Next steps

Not yet implemented. Recommend Option 1 as the most surgical real fix
(driver-only, directly closes the hang using a pipe already proven to
work), with Option 2 as a reasonable alternative or complement. Option 3's
full per-port form is ruled out by the endpoint/PMA budget above; its
shared-endpoint variant is a possible future direction but a much bigger
lift and not recommended as a near-term fix for this specific issue.
