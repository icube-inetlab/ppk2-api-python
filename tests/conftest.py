"""Pytest configuration for the PPK2 driver's own test suite.

Two tiers, mirroring the parent project's convention:

* default  : pure software, runs anywhere (no serial port is ever opened).
* ``ppk2`` : needs a PPK2 connected over USB; enabled with ``--run-ppk2``.

The driver is imported the way the application imports it (``from ppk2 import
PPK2_API``), so the directory *containing* this package must be on ``sys.path``.
When the suite runs from inside the submodule that directory is not there yet,
hence the bootstrap below.
"""

import sys
from pathlib import Path

import pytest

# .../<parent>/ppk2/tests/conftest.py -> add <parent> so "import ppk2" resolves
# to the driver package this test suite lives in.
_PACKAGE_PARENT = str(Path(__file__).resolve().parents[2])
if _PACKAGE_PARENT not in sys.path:
    sys.path.insert(0, _PACKAGE_PARENT)


def pytest_addoption(parser):
    try:
        parser.addoption(
            "--run-ppk2",
            action="store_true",
            default=False,
            help="run tests that require a PPK2 device connected over USB",
        )
    except ValueError:
        # An outer conftest (the parent project's) already registered the flag;
        # collecting both suites in one run must not fail on the duplicate.
        pass


def pytest_collection_modifyitems(config, items):
    if config.getoption("--run-ppk2"):
        return
    skip = pytest.mark.skip(reason="needs --run-ppk2 (opt-in tier 'ppk2')")
    for item in items:
        # Markers only: "ppk2" also appears in item.keywords through the node
        # names (the package directory is itself called ppk2).
        if item.get_closest_marker("ppk2") is not None:
            item.add_marker(skip)
