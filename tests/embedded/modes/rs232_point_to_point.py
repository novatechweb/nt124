"""Tests that apply to the RS232 point-to-point setup: ttyNT8-15 patched as
null-modem pairs, with the transceivers in RS232 mode.

Full-duplex, so like RS422 4-wire point-to-point this reuses
functional/common/*.py and support.PairTestCase directly, the same test
classes fiber_point_to_point.py runs. What makes RS232 different is that
the modem lines (RTS/CTS, DTR/DSR/DCD/RI) are real here, so
functional/rs232/ adds a wiring check, status-update tests and an RTS/CTS
flow-control test on top. TestFlowControl is in the list as-is -- it
assumes nothing about what the CTS pin reads, only that the port is never
left stuck.

Fill in wiring/pairs.toml with the pairs as actually cabled for RS232 (see
wiring/pairs.example.toml), and run functional/common/test_pair_topology.py
and functional/rs232/test_modem_line_wiring.py first on any freshly wired
fixture. The fixture is expected to use the harness cables that carry an RI
conductor (RTS fans out to the far CTS and RI); the older premade cables never
drive RI, so the wiring test fails on every pair with them.

Run with: python3 run_mode.py rs232_point_to_point
"""
from functional.common.test_baud_mismatch import TestBaudMismatch
from functional.common.test_boundary_sizes import TestBoundarySizes
from functional.common.test_concurrent_mixed_baud import TestConcurrentMixedBaud
from functional.common.test_concurrent_pairs import TestConcurrentPairs
from functional.common.test_every_supported_baud import TestEverySupportedBaud
from functional.common.test_flow_control import TestFlowControl
from functional.common.test_frame_formats import TestFrameFormats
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
from functional.common.test_slow_baud_stream import TestSlowBaudStream
from functional.common.test_tx_empty_timing import TestTxEmptyTiming
from functional.common.test_tx_rx_one_way import TestTxRxOneWay
from functional.rs232.test_break_received import TestBreakReceivedAsZeroByte
from functional.rs232.test_concurrent_pairs_with_modem_toggling import TestConcurrentPairsWithModemToggling
from functional.rs232.test_lines_across_reconfigure import TestLinesAcrossReconfigure
from functional.rs232.test_lines_toggled_while_transmitting import TestLinesToggledWhileTransmitting
from functional.rs232.test_modem_line_events import TestModemLineEvents
from functional.rs232.test_modem_line_wiring import TestModemLineWiring
from functional.rs232.test_open_close_lines import TestOpenCloseLines
from functional.rs232.test_rts_cts_flow_control import TestRtsCtsFlowControl
from functional.rs232.test_rts_cts_gated_transitions import TestRtsCtsGatedTransitions
from functional.rs232.test_rts_cts_both_ends import TestRtsCtsBothEnds
from functional.rs232.test_rts_cts_mid_stream import TestRtsCtsMidStream

TEST_CASES = [
    TestPairTopology,
    TestModemLineWiring,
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
    TestBreakReceivedAsZeroByte,
    TestBaudMismatch,
    TestFlowControl,
    TestModemLineEvents,
    TestOpenCloseLines,
    TestLinesAcrossReconfigure,
    TestLinesToggledWhileTransmitting,
    TestConcurrentPairsWithModemToggling,
    TestRtsCtsFlowControl,
    TestRtsCtsMidStream,
    TestRtsCtsBothEnds,
    TestRtsCtsGatedTransitions,
]

WIRING = "pairs"  # wiring/pairs.toml, patched for RS232 null-modem pairs
