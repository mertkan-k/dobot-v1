"""Test-suite wiring shared by unit and hardware tests.

Everything under ``tests/hardware/`` is marked ``hardware`` automatically and skipped by
default (see ``addopts`` in pyproject.toml). To run it against a real arm::

    pytest -m hardware --port COM7 -v -s
"""

import os
from pathlib import Path

import pytest

HARDWARE_DIR = Path(__file__).parent / 'hardware'
DEFAULT_PORT = os.environ.get('DOBOT_PORT', 'COM7')


def pytest_addoption(parser):
    parser.addoption('--port', default=DEFAULT_PORT,
                     help=f'serial port of the Dobot V1.0 (default {DEFAULT_PORT}, '
                          'or $DOBOT_PORT)')


def pytest_collection_modifyitems(config, items):
    for item in items:
        if HARDWARE_DIR in Path(item.fspath).parents:
            item.add_marker(pytest.mark.hardware)
