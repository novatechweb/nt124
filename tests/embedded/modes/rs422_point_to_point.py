"""Tests that apply to the RS422 (4-wire) point-to-point setup: the same
two cards and crossing pattern as RS485 2-wire point-to-point (ttyNT8-11
wired card-to-card to ttyNT12-15), with the transceiver mode-select
switched to RS422 4-wire and TX+/TX- crossed to RX+/RX- per pair instead
of a single shared A/B pair -- see wiring/pairs.example.toml.

Unlike RS485 2-wire, this link is genuinely full-duplex: TX and RX are
separate physical pairs, so there's no shared-wire contention the way
RS485PairTestCase's docstring describes. The firmware's `dir` GPIO still
toggles around TX activity the same as always (it doesn't know or care
which transceiver mode is wired), but that only gates the TX driver --
never RX -- so it has no effect on a dedicated RX pair. That means this
mode needs none of RS485 2-wire point-to-point's half-duplex adaptations:
it reuses the functional/common/*.py tests and support.PairTestCase
directly, the same classes fiber_point_to_point.py runs, with no changes.

It also runs tests fiber_point_to_point.py doesn't: baud mismatch, frame
formats, RX idle flush latency, slow-baud streaming, TX-empty timing, RTS/CTS
flow control request, the parity test (TestParityMismatch) and
functional/rs422/test_pair_break_not_transmitted.py. That last one checks
that a break never reaches the far port, because send_break doesn't raise the
dir pin (see known_issues/send-break-does-not-drive-dir-or-honor-duration.md).
It also fails on every pair if a port is left in RS232 mode, so a failure
there means checking each port's transceiver mode first.

Run functional/common/test_pair_topology.py first on a freshly cabled
fixture; it is the first test in this list.

Run with: python3 run_mode.py rs422_point_to_point
"""
from functional.common.test_baud_mismatch import TestBaudMismatch
from functional.common.test_boundary_sizes import TestBoundarySizes
from functional.common.test_concurrent_mixed_baud import TestConcurrentMixedBaud
from functional.common.test_concurrent_pairs import TestConcurrentPairs
from functional.common.test_every_supported_baud import TestEverySupportedBaud
from functional.common.test_flow_control import TestFlowControl
from functional.common.test_line_coding import TestLineCoding
from functional.common.test_loopback_bulk import TestLoopbackBulk
from functional.common.test_loopback_small import TestLoopbackSmall
from functional.common.test_noisy_neighbor import TestNoisyNeighbor
from functional.common.test_pair_topology import TestPairTopology
from functional.common.test_parity_mismatch import TestParityMismatch
from functional.common.test_port_churn import TestPortChurn
from functional.common.test_random_stress import TestRandomStress
from functional.common.test_reconfigure_under_traffic import TestReconfigureUnderTraffic
from functional.common.test_rx_idle_flush_latency import TestRxIdleFlushLatency
from functional.common.test_frame_formats import TestFrameFormats
from functional.common.test_slow_baud_stream import TestSlowBaudStream
from functional.common.test_tx_empty_timing import TestTxEmptyTiming
from functional.common.test_tx_rx_one_way import TestTxRxOneWay
from functional.rs422.test_pair_break_not_transmitted import TestPairBreakNotTransmitted

TEST_CASES = [
    TestPairTopology,
    TestLoopbackSmall,
    TestLoopbackBulk,
    TestLineCoding,
    TestEverySupportedBaud,
    TestTxRxOneWay,
    TestConcurrentPairs,
    TestConcurrentMixedBaud,
    TestBoundarySizes,
    TestNoisyNeighbor,
    TestPortChurn,
    TestReconfigureUnderTraffic,
    TestRandomStress,
    TestSlowBaudStream,
    TestTxEmptyTiming,
    TestFrameFormats,
    TestRxIdleFlushLatency,
    TestParityMismatch,
    TestPairBreakNotTransmitted,
    TestBaudMismatch,
    TestFlowControl,
]

WIRING = "pairs"  # wiring/pairs.toml, patched for RS422 4-wire point-to-point
