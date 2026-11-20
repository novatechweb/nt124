"""Tests that apply to the fiber point-to-point setup: two cards wired
card-to-card in pairs -- see wiring/pairs.example.toml.

Run with: python3 run_mode.py fiber_point_to_point
"""
from functional.common.test_boundary_sizes import TestBoundarySizes
from functional.common.test_concurrent_mixed_baud import TestConcurrentMixedBaud
from functional.common.test_concurrent_pairs import TestConcurrentPairs
from functional.common.test_every_supported_baud import TestEverySupportedBaud
from functional.common.test_line_coding import TestLineCoding
from functional.common.test_loopback_bulk import TestLoopbackBulk
from functional.common.test_loopback_small import TestLoopbackSmall
from functional.common.test_noisy_neighbor import TestNoisyNeighbor
from functional.common.test_port_churn import TestPortChurn
from functional.common.test_random_stress import TestRandomStress
from functional.common.test_reconfigure_under_traffic import TestReconfigureUnderTraffic
from functional.common.test_tx_rx_one_way import TestTxRxOneWay

TEST_CASES = [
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
]

WIRING = "pairs"  # wiring/pairs.toml
