"""Tests that apply to the fiber multi-drop ring (ECHO) setup.

NOT a symmetric shared bus like RS485 -- see FiberRingTestCase's
docstring in support.py for the full topology. wiring/ring.toml's port
order must match the actual physical cabling sequence, with the LAST
port in the list being the one physically configured (via I2C port
expander -- a real hardware setting) in point-to-point mode as a
non-relaying master/terminator.

Run test_ring_topology.py first on any freshly-wired or
freshly-configured fixture -- it's also the empirical check for whether
wiring/ring.toml's order actually matches the physical cabling direction.

Run with: python3 run_mode.py fiber_echo
"""
from functional.fiber.test_ring_back_to_back import TestRingBackToBack
from functional.fiber.test_ring_baud_mismatch import TestRingBaudMismatch
from functional.fiber.test_ring_boundary_sizes import TestRingBoundarySizes
from functional.fiber.test_ring_break import TestRingBreak
from functional.fiber.test_ring_bulk import TestRingBulk
from functional.fiber.test_ring_collision import TestRingCollision
from functional.fiber.test_ring_line_coding import TestRingLineCoding
from functional.fiber.test_ring_port_churn import TestRingPortChurn
from functional.fiber.test_ring_port_churn_under_traffic import TestRingPortChurnUnderTraffic
from functional.fiber.test_ring_random_stress import TestRingRandomStress
from functional.fiber.test_ring_round_robin_stress import TestRingRoundRobinStress
from functional.fiber.test_ring_rts_blocks_relay import TestRingRtsBlocksRelay
from functional.fiber.test_ring_simultaneous_senders_shape import TestRingSimultaneousSendersShape
from functional.fiber.test_ring_topology import TestRingTopology
from functional.fiber.test_ring_turnaround import TestRingTurnaround

TEST_CASES = [
    TestRingTopology,
    TestRingBulk,
    TestRingBoundarySizes,
    TestRingLineCoding,
    TestRingPortChurn,
    TestRingPortChurnUnderTraffic,
    TestRingBreak,
    TestRingBackToBack,
    TestRingRtsBlocksRelay,
    TestRingBaudMismatch,
    TestRingCollision,
    TestRingSimultaneousSendersShape,
    TestRingTurnaround,
    TestRingRoundRobinStress,
    TestRingRandomStress,
]

WIRING = "ring"  # wiring/ring.toml
