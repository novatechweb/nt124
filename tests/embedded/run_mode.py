#!/usr/bin/env python3
"""Run exactly the test classes one mode's manifest declares.

Usage:
    python3 run_mode.py fiber_point_to_point
    python3 run_mode.py fiber_point_to_point -v

Each mode under modes/ is a plain Python module declaring a hardcoded
TEST_CASES list -- the exact TestCase classes that mode applies to. The
same class can appear in more than one mode's list with zero duplication
(e.g. a termination-resistor test shared by rs485 and rs422). Each mode
also names which wiring/<name>.toml shape it expects via WIRING (see
support.py's PairTestCase/RingTestCase and wiring/*.example.toml).

Nothing here can confirm the fixture was actually physically re-patched
for a given wiring shape -- there's no electronically-switched transceiver
on this rig the way tests/transceiver.py's BusPirate gives the host suite
-- so this only checks that the expected wiring/<name>.toml file exists,
and prints a reminder to double check the physical patching either way.
"""
from __future__ import annotations

import argparse
import importlib
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", help="module name under modes/, e.g. fiber_point_to_point")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    try:
        manifest = importlib.import_module(f"modes.{args.mode}")
    except ModuleNotFoundError as e:
        print(f"no such mode {args.mode!r} (no modes/{args.mode}.py): {e}")
        return 2

    wiring_name = getattr(manifest, "WIRING", None)
    if wiring_name:
        wiring_file = pathlib.Path(__file__).parent / "wiring" / f"{wiring_name}.toml"
        status = "found" if wiring_file.exists() else "MISSING"
        print(f"mode {args.mode!r} expects {wiring_name!r} wiring "
              f"({wiring_file.name}, {status}) -- confirm the fixture is "
              f"physically patched for that topology before trusting results")

    if not manifest.TEST_CASES:
        print(f"mode {args.mode!r} has no TEST_CASES yet")
        return 0

    suite = unittest.TestSuite()
    loader = unittest.TestLoader()
    for case in manifest.TEST_CASES:
        suite.addTests(loader.loadTestsFromTestCase(case))

    runner = unittest.TextTestRunner(verbosity=2 if args.verbose else 1)
    result = runner.run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
