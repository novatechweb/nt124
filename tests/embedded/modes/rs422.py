"""Tests that apply to the RS422 4-wire master/slave bus setup: all 8 ports
(ttyNT8-ttyNT15) on one bus with the transceivers in RS422 mode, the LAST
port in wiring/ring.toml being the master -- see wiring/ring.example.toml
and RS422BusTestCase's docstring in support.py.

The master's TX pair feeds every slave's RX; the slaves' TX pairs are
joined and feed only the master's RX. A master transmission reaches every
slave (not the master itself), a slave's reaches only the master.

Run test_bus_topology.py first on any freshly wired fixture.

Run with: python3 run_mode.py rs422
"""
from functional.rs422.test_bus_baud_mismatch import TestBusBaudMismatch
from functional.rs422.test_bus_break import TestBusBreak
from functional.rs422.test_bus_frame_formats import TestBusFrameFormats
from functional.rs422.test_bus_topology import TestBusTopology
from functional.rs422.test_master_and_slave_simultaneous import \
    TestMasterAndSlaveSimultaneous
from functional.rs422.test_bus_line_coding import TestBusLineCoding
from functional.rs422.test_bus_parity_mismatch import TestBusParityMismatch
from functional.rs422.test_bus_port_churn import (TestBusPortChurn,
                                                  TestBusPortChurnUnderTraffic)
from functional.rs422.test_bus_reconfigure import TestBusReconfigure
from functional.rs422.test_bus_slow_baud_stream import \
    TestBusSlowBaudStream
from functional.rs422.test_bus_sizes import TestBusSizes
from functional.rs422.test_bus_stress import TestBusStress
from functional.rs422.test_slave_collision import TestSlaveCollision
from functional.rs422.test_slave_turnaround import TestSlaveTurnaround

TEST_CASES = [
    TestBusTopology,
    TestBusSizes,
    TestBusLineCoding,
    TestBusStress,
    TestBusPortChurn,
    TestBusPortChurnUnderTraffic,
    TestBusBreak,
    TestBusReconfigure,
    TestBusSlowBaudStream,
    TestBusBaudMismatch,
    TestBusParityMismatch,
    TestSlaveTurnaround,
    TestMasterAndSlaveSimultaneous,
    TestSlaveCollision,
    TestBusFrameFormats,
]

WIRING = "ring"  # wiring/ring.toml
