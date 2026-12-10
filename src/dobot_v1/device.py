"""Serial connection to the original Dobot arm (V1.0).

The V1.0 controller is an Arduino Mega running Dobot's stock firmware. It
broadcasts fixed 42-byte frames at 9600 baud, ~14 per second::

    0xA5 | 10 x float32 little-endian | 0x5A

Opening a serial port normally asserts DTR/RTS, which reboots the Mega. That
reboot is what makes the gripper snap open/closed on every connect, so this
driver deasserts both lines *before* opening the port and leaves them that way.
Pass ``reset=True`` when you do want the reboot - it is also the only way to
recover the controller once it stops broadcasting.

Command frames follow the official "Dobot Communication Protocol" for firmware
Dobot_V1.X_XXX.hex: the first float selects the function and
the rest carry its arguments.
"""

from __future__ import annotations

import time
from collections.abc import Sequence

import serial

from .protocol import BAUD_RATE, STATUS_FIELDS, _take_frame, encode_frame

BOOT_DELAY = 2.5  # bootloader + firmware startup, only paid when we reset on purpose

__all__ = ['BOOT_DELAY', 'DobotV1', 'PoseFault']


class PoseFault(RuntimeError):
    """The controller is broadcasting well-formed frames full of non-finite values.

    Its kinematics have blown up - seen after the arm is driven into a limit. The
    frames keep coming, so this is not a timeout, and only a reboot clears it.
    """


class DobotV1:
    """Talks to a Dobot V1.0 controller over its 9600-baud framed protocol."""

    def __init__(self, port: str, reset: bool = False) -> None:
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = BAUD_RATE
        self.ser.timeout = 0.1
        # pyserial applies these while configuring the port inside open(), so with
        # reset=False the Mega never sees the DTR edge that triggers its auto-reset.
        self.ser.dtr = reset
        self.ser.rts = reset
        self.ser.open()
        if reset:
            self.ser.dtr = False
            self.ser.rts = False
            time.sleep(BOOT_DELAY)
        self.ser.reset_input_buffer()
        self._buf = bytearray()

    def __enter__(self) -> DobotV1:
        return self

    def __exit__(self, *exc_info: object) -> None:
        self.close()

    def close(self) -> None:
        self.ser.close()

    def status(self, timeout: float = 3.0) -> dict[str, float]:
        """Return the controller's latest telemetry frame as a dict of STATUS_FIELDS."""
        deadline = time.time() + timeout
        rejected = 0
        while time.time() < deadline:
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if chunk:
                self._buf.extend(chunk)
                values, dropped = _take_frame(self._buf)
                rejected += dropped
                if values is not None:
                    return dict(zip(STATUS_FIELDS, values, strict=True))
        if rejected:
            raise PoseFault(
                f'{self.ser.port} is sending {rejected} well-formed frames with non-finite '
                'values - the arm\'s kinematics have faulted, usually after being driven into '
                'a limit. Reboot the controller to clear it.'
            )
        raise TimeoutError(
            f'no status frame from Dobot on {self.ser.port} within {timeout}s - check power and '
            'cable, that no other app (e.g. DobotStudio) holds the port, and that the controller '
            'is not wedged by an earlier command frame (reconnect with reset=True to recover)'
        )

    def send(self, values: Sequence[float]) -> None:
        """Write one command frame; ``values`` is zero-padded to the 10 payload floats.

        Each telemetry frame doubles as the controller's credit signal - it means one
        slot just freed up in its command FIFO (spec 1.2). Send at most one frame per
        frame received, or the FIFO overruns and the controller stops responding.
        """
        self.ser.write(encode_frame(values))
        self.ser.flush()
