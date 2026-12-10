# RX data is lost when the host is late collecting a port's IN packets

**Severity:** Medium. Whole 29-byte RX buffers are silently dropped from
the middle of a stream, with no error visible to the application. It needs a
port receiving at or near line rate and a host that is a few milliseconds
late collecting that port's IN packets, which a loaded host can easily be.

**Confidence:** Measured on hardware. A long-running soak test saw gaps in
the received stream. The bytes after each gap were exactly the stream bytes
that belong further on, so data was skipped, not corrupted: 29, 58 and 87
bytes (whole packets) and once 1,517 bytes. A temporary firmware counter on
the overwrite branch below counted 19 and then 24 overwrites on the
receiving port, with the USART overrun counter at 0 on every port. The
counters have since been removed. It happened within seconds under heavy
host load (16 busy loops, `scp`, the soak at real-time priority), and once
after about 14 hours with no extra load. It also happened with the soak's
modem-line handshake off. Why the host is late was not determined.

**Files:**
- `src/project/uart/uart.c` -- `process_rx()` (the `RX_NEED_SERVICE`
  branch), `send_rx()`, `send_ctrl_update()`.
- The kernel driver's `nt124_process_status()` (not in a tracked source tree
  in this repo) ignores the overrun bit described below.

## The mechanism

1. Each port has two 29-byte RX buffers (`NUM_RX_BUFFERS`, `RX_BUFFER_SIZE`).
   DMA fills one while the other waits to be sent on the port's IN endpoint.
2. `send_rx()` writes the full buffer with `usbd_ep_write_packet()`, which
   fails if the endpoint still holds a packet the host has not collected.
   That packet can be earlier RX data or a bare status update from
   `send_ctrl_update()`, which uses the same endpoint. The buffer stays
   pending.
3. DMA has already moved on to the other buffer. When that one fills,
   `process_rx()` flips back and overwrites the unsent buffer. There are only
   two slots, so nothing can hold a third buffer's worth.
4. At 115200 8O1 one buffer takes about 2.8 ms to arrive, so a port at line
   rate loses data once the host is about that late. With the endpoint
   uncollected for N buffer-times, about N-1 buffers are lost and the stream
   then continues with the newest data.

## Why nothing notices

The firmware does flag it: `process_rx()` sets `RX_OR_ERROR`, which
`send_rx()` reports as `ACM_CTRL_OVERRUN` in the next packet header. The
kernel driver stores the header but never acts on that bit, so the host sees
no overrun count or error. `dmesg` stays clean.

Related: `kernel-rx-throttle-can-deadlock-tcdrain.md` covers the extreme case
where the host stops collecting a port altogether (a throttled tty) and the
`tcdrain()` hang that follows. This entry is the case where the host is only
late, with no throttle and no hang.

## Decision

Not fixing this in the firmware. A deeper RX ring would only delay the
loss and would complicate the RX path (`process_rx()`/`send_rx()` hardcode
two ping-pong buffers). The limit is accepted: data can be dropped when the
host CPU is under load, as with any USB-serial adapter that has no flow
control.

## If it is revisited

- Surface the loss: the driver could count the overrun bit into
  `icount.overrun` so applications can see it (driver-only, no reflash).
- Reduce it: more RX buffers per port in the firmware, at the cost above and
  with less benefit at higher baud rates, where a buffer fills much faster.
