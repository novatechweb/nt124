"""Tests that apply to the RS485 2-wire multi-drop bus setup: all 8 ports
(ttyNT8-ttyNT15) wired together on one shared half-duplex bus -- see
wiring/ring.example.toml.

Run with: python3 run_mode.py rs485
"""
from functional.rs485.test_back_to_back_senders import TestBackToBackSenders
from functional.rs485.test_boundary_sizes import TestBoundarySizes
from functional.rs485.test_break import TestBreak
from functional.rs485.test_broadcast import TestBroadcast
from functional.rs485.test_broadcast_bulk import TestBroadcastBulk
from functional.rs485.test_collision import TestCollision
from functional.rs485.test_line_coding import TestLineCoding
from functional.rs485.test_port_churn import TestPortChurn
from functional.rs485.test_port_churn_under_traffic import TestPortChurnUnderTraffic
from functional.rs485.test_random_stress import TestRandomStress
from functional.rs485.test_round_robin_stress import TestRoundRobinStress
from functional.rs485.test_turnaround import TestTurnaround

TEST_CASES = [
    TestBroadcast,
    TestBackToBackSenders,
    TestBroadcastBulk,
    TestLineCoding,
    TestBoundarySizes,
    TestRandomStress,
    TestPortChurn,
    TestPortChurnUnderTraffic,
    TestTurnaround,
    TestRoundRobinStress,
    TestCollision,
    TestBreak,
]

WIRING = "ring"  # wiring/ring.toml
