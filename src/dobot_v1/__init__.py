"""Python driver for the original Dobot V1.0 robot arm.

Quick start::

    import dobot_v1

    with dobot_v1.DobotV1('COM7') as arm:          # or '/dev/ttyUSB0'
        pose = arm.status()
        arm.send(dobot_v1.build_move_to(pose['x'], pose['y'], pose['z'] + 20))

The frame builders in :mod:`dobot_v1.protocol` are pure functions and need no hardware;
:class:`DobotV1` owns the serial port.
"""

from importlib.metadata import PackageNotFoundError, version

from . import protocol
from .device import BOOT_DELAY, DobotV1, PoseFault
from .protocol import *  # noqa: F403 - the protocol constants are the public API

try:
    __version__ = version('dobot-v1')
except PackageNotFoundError:  # running from a source checkout without installing
    __version__ = '0.0.0+unknown'

__all__ = [*protocol.__all__, 'BOOT_DELAY', 'DobotV1', 'PoseFault', '__version__']
