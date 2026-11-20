"""Tests that apply to the RS485 2-wire point-to-point setup: ttyNT8-11
wired card-to-card to ttyNT12-15 (same crossing pattern as fiber
point-to-point, just the other two cards) -- see wiring/pairs.example.toml.

Unlike fiber point-to-point, this link is still electrically half-duplex
(RS485 2-wire): each pair's two ends must never transmit at once. Direction
switching itself needs no test-level handling -- see RS485PairTestCase's
docstring in support.py -- but every test here uses half_duplex_round_trip()
rather than fiber_point_to_point's loopback_round_trip() wherever a genuine
round trip is involved.

Run with: python3 run_mode.py rs485_point_to_point
"""
from functional.rs485.test_pair_boundary_sizes import TestPairBoundarySizes
from functional.rs485.test_pair_collision import TestPairCollision
from functional.rs485.test_pair_concurrent import TestPairConcurrent
from functional.rs485.test_pair_concurrent_mixed_baud import TestPairConcurrentMixedBaud
from functional.rs485.test_pair_every_supported_baud import TestPairEverySupportedBaud
from functional.rs485.test_pair_frame_formats import TestPairFrameFormats
from functional.rs485.test_pair_line_coding import TestPairLineCoding
from functional.rs485.test_pair_loopback_bulk import TestPairLoopbackBulk
from functional.rs485.test_pair_loopback_small import TestPairLoopbackSmall
from functional.rs485.test_pair_noisy_neighbor import TestPairNoisyNeighbor
from functional.rs485.test_pair_port_churn import TestPairPortChurn
from functional.rs485.test_pair_random_stress import TestPairRandomStress
from functional.rs485.test_pair_reconfigure_under_traffic import TestPairReconfigureUnderTraffic
from functional.rs485.test_pair_tx_rx_one_way import TestPairTxRxOneWay

TEST_CASES = [
    TestPairLoopbackSmall,
    TestPairLoopbackBulk,
    TestPairLineCoding,
    TestPairEverySupportedBaud,
    TestPairTxRxOneWay,
    TestPairConcurrent,
    TestPairConcurrentMixedBaud,
    TestPairBoundarySizes,
    TestPairCollision,
    TestPairNoisyNeighbor,
    TestPairPortChurn,
    TestPairReconfigureUnderTraffic,
    TestPairRandomStress,
    TestPairFrameFormats,
]

WIRING = "pairs"  # wiring/pairs.toml, patched for RS485 2-wire point-to-point
