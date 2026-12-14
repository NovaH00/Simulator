"""Run the controller test suite."""

import unittest
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parents[2] / "tests"


def main() -> None:
    """Discover and run all controller tests."""
    suite = unittest.TestLoader().discover(str(TESTS_DIR))
    result = unittest.TextTestRunner(verbosity=2).run(suite)

    if not result.wasSuccessful():
        raise SystemExit(1)
