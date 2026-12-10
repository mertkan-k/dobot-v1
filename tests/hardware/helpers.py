"""Helpers for the Dobot V1.0 hardware move tests: settle, move, report the delta."""

import time

import dobot_v1

FIELDS = ('x', 'y', 'z', 'r', 'base', 'rear_arm', 'fore_arm')
MOVE_FIELDS = ('x', 'y', 'z', 'r')

STEP = 25.0  # mm or degrees per commanded move
MIN_MOVE = 3.0  # below this a change is indistinguishable from telemetry jitter

SETTLE_QUIET = 2.5  # pose must hold still this long to count as settled
SETTLE_LIMIT = 20.0
BOOT_QUIET = 1.5
BOOT_LIMIT = 12.0


class Arm:
    """Thin test helper: settle, send one move, settle again, report the delta."""

    def __init__(self, device):
        self._device = device

    def settle(self, quiet=SETTLE_QUIET, limit=SETTLE_LIMIT):
        """Return the pose once it has stopped changing for `quiet` seconds."""
        start = time.time()
        last = self._device.status(timeout=2.0)
        steady = time.time()
        while time.time() - start < limit:
            try:
                pose = self._device.status(timeout=1.0)
            except TimeoutError:
                continue
            if any(abs(pose[k] - last[k]) > 0.3 for k in FIELDS):
                steady = time.time()
            last = pose
            if time.time() - steady >= quiet:
                break
        return last

    def move(self, dx=0.0, dy=0.0, dz=0.0, dr=0.0):
        """Command one relative move and return (before, after, delta)."""
        before = self.settle()
        self._device.send(dobot_v1.build_move_to(
            before['x'] + dx, before['y'] + dy, before['z'] + dz, before['r'] + dr,
            mode=dobot_v1.MOVE_MOVJ))
        after = self.settle()
        delta = {k: after[k] - before[k] for k in FIELDS}
        print('    commanded ' + format_offsets(dx, dy, dz, dr)
              + ' -> actual ' + format_delta(delta))
        return before, after, delta


def format_offsets(dx, dy, dz, dr):
    parts = [f'{n}{v:+.0f}' for n, v in (('x', dx), ('y', dy), ('z', dz), ('r', dr)) if v]
    return ' '.join(parts) or 'nothing'


def format_delta(delta):
    return ' '.join(f'{k}={delta[k]:+7.2f}' for k in MOVE_FIELDS)


def moved(delta):
    return max(abs(delta[k]) for k in MOVE_FIELDS) >= MIN_MOVE
