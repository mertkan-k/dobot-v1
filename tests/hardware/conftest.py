"""Fixtures for the Dobot V1.0 hardware move tests.

The `arm` fixture is function-scoped on purpose: every test reboots the controller
first, so each move starts from a known state instead of inheriting the previous
test's position.
"""

import pytest
import serial

import dobot_v1

from helpers import BOOT_LIMIT, BOOT_QUIET, Arm


@pytest.fixture
def arm(request):
    port = request.config.getoption('--port')
    try:
        device = dobot_v1.DobotV1(port, reset=True)
    except serial.SerialException as exc:
        pytest.skip(f'cannot open {port}: {exc}')
    try:
        helper = Arm(device)
        try:
            helper.settle(quiet=BOOT_QUIET, limit=BOOT_LIMIT)
        except TimeoutError:
            pytest.skip(f'no telemetry from {port} after reset - is the arm powered?')
        yield helper
    finally:
        device.close()
