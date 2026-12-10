"""Thin pyserial wrapper for one nt124 port, reached through the in-kernel
driver's /dev/ttyNT* device node.

Kept as its own copy (not imported from tests/embedded/peer.py) so the soak
folder is self-contained and can be copied to the target machine on its own.
"""
from __future__ import annotations

import threading
import time

import serial

_PARITY = {"n": serial.PARITY_NONE, "o": serial.PARITY_ODD, "e": serial.PARITY_EVEN}
_STOPBITS = {1.0: serial.STOPBITS_ONE, 1.5: serial.STOPBITS_ONE_POINT_FIVE,
             2.0: serial.STOPBITS_TWO}


class Port:
    """One nt124 port, reached via /dev/ttyNT*."""

    def __init__(self, device_path: str):
        self.device_path = device_path
        self._ser: serial.Serial | None = None
        # The driver sends each RTS/DTR change to the board after dropping its
        # own lock, so two threads changing the two lines can arrive reordered.
        self._line_lock = threading.Lock()

    def open(self, baud: int, databits: int, parity: str, stopbits: float,
             write_timeout: float) -> None:
        self._ser = serial.Serial(
            port=self.device_path,
            baudrate=baud,
            bytesize=databits,
            parity=_PARITY[parity],
            stopbits=_STOPBITS[stopbits],
            timeout=0.2,
            write_timeout=write_timeout,
        )
        # The kernel driver turns this into a SET_FLOW_CONTROL request; the
        # soak never uses the hardware CTS gate.
        self._ser.rtscts = False

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    # -- data plane -----------------------------------------------------
    def write(self, data: bytes) -> int:
        return self._ser.write(data)

    def drain(self) -> None:
        """Block until the port has finished transmitting (tcdrain())."""
        self._ser.flush()

    def read_available(self) -> bytes:
        """Read whatever is buffered, blocking up to the read timeout if
        nothing is waiting yet."""
        n = self._ser.in_waiting or 1
        return self._ser.read(n)

    def flush_input(self) -> None:
        self._ser.reset_input_buffer()

    def read_payload(self, nbytes: int, timeout: float = 2.0) -> bytes:
        """Accumulate at least `nbytes`, giving up after `timeout`s of
        silence (the deadline resets whenever data arrives)."""
        out = bytearray()
        deadline = time.monotonic() + timeout
        while len(out) < nbytes and time.monotonic() < deadline:
            chunk = self._ser.read(min(4096, nbytes - len(out)))
            if chunk:
                out.extend(chunk)
                deadline = time.monotonic() + timeout
        return bytes(out)

    # -- modem lines ------------------------------------------------------
    @property
    def cts(self) -> bool: return self._ser.cts

    @property
    def dsr(self) -> bool: return self._ser.dsr

    def set_rts(self, value: bool) -> None:
        with self._line_lock:
            self._ser.rts = value

    def set_dtr(self, value: bool) -> None:
        with self._line_lock:
            self._ser.dtr = value
