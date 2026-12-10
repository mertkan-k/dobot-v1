"""Measure the arm's real travel limits by jogging each axis to its extreme.

This is a hardware test and it moves the arm through its whole workspace - make sure
the area is clear first, and stop dobot-server because it holds the port::

    pytest tests/hardware/test_hardware_limits.py -m hardware --port COM7 -v -s

The point is to replace the estimated RADIUS_LIMITS/Z_LIMITS in server.py with measured
values. The summary at the end prints what the arm actually did.
"""

import math
import time

import pytest
import serial

import dobot_v1
from dobot_v1.server import controller as server

# These limits were removed from the server when it stopped refusing motion (see the note
# in dobot_v1/server/controller.py), so this module has nothing left to compare against.
if not all(hasattr(server, n) for n in ('Z_LIMITS', 'RADIUS_LIMITS', 'Z_FLOOR')):
    pytest.skip('needs Z_LIMITS / RADIUS_LIMITS / Z_FLOOR, which the server no longer '
                'defines - restore them or update this test', allow_module_level=True)
SWEEP_SPEED = 30.0      # gentler than the UI default; this drives into hard stops
JOG_REFRESH = 0.2
STALL_SECONDS = 2.5     # no movement for this long means we have hit the limit
START_GRACE = 3.5       # the arm ramps up, so do not judge a stall before this
SWEEP_TIMEOUT = 35.0
POSE_KEYS = ('x', 'y', 'z', 'r')

# The desk is an obstacle the arm cannot feel, so downward sweeps are never run and
# every sweep aborts if the gripper drifts near the floor.
FLOOR_Z = server.Z_LIMITS[0]
SAFE_Z = FLOOR_Z + 40.0
# Every sweep starts here. Without it each measurement would begin wherever the previous
# sweep left the arm - typically jammed in a corner, which makes the next axis look far
# more restricted than it is.
HOME = (200.0, 0.0, SAFE_Z, 0.0)

JOG_CODES = {
    ('x', 1): dobot_v1.JOG_X_POS, ('x', -1): dobot_v1.JOG_X_NEG,
    ('y', 1): dobot_v1.JOG_Y_POS, ('y', -1): dobot_v1.JOG_Y_NEG,
    ('z', 1): dobot_v1.JOG_Z_POS, ('z', -1): dobot_v1.JOG_Z_NEG,
    ('r', 1): dobot_v1.JOG_SERVO_POS, ('r', -1): dobot_v1.JOG_SERVO_NEG,
}

measured = {}


def _settle(device, quiet=1.0, limit=15.0):
    start = time.time()
    last = device.status(timeout=3.0)
    steady = time.time()
    while time.time() - start < limit:
        try:
            pose = device.status(timeout=1.0)
        except TimeoutError:
            continue
        if any(abs(pose[k] - last[k]) > 0.3 for k in POSE_KEYS):
            steady = time.time()
        last = pose
        if time.time() - steady >= quiet:
            break
    return last


def _home(device):
    """Return to HOME so each sweep is measured from identical conditions."""
    device.send(dobot_v1.build_move_to(*HOME))
    pose = _settle(device, quiet=1.5, limit=25.0)
    return pose


def _sweep(device, axis, direction):
    """Jog until the arm stops moving and return (extreme pose, why it stopped)."""
    code = JOG_CODES[(axis, direction)]
    pose = _settle(device)
    last = dict(pose)
    moved_at = time.time()
    sent_at = 0.0
    started = time.time()
    reason = 'stalled'
    try:
        while time.time() - started < SWEEP_TIMEOUT:
            now = time.time()
            if now - sent_at >= JOG_REFRESH:
                device.send(dobot_v1.build_jog(code, speed=SWEEP_SPEED))
                sent_at = now
            try:
                pose = device.status(timeout=1.0)
            except dobot_v1.PoseFault:
                return last, 'kinematics fault'
            except TimeoutError:
                continue
            if any(abs(pose[k] - last[k]) > 0.3 for k in POSE_KEYS):
                moved_at = now
            last = dict(pose)
            if pose['z'] < FLOOR_Z:
                return last, 'stopped at the desk'
            if now - started >= START_GRACE and now - moved_at >= STALL_SECONDS:
                break
        else:
            reason = 'timed out'
    finally:
        # Never leave the arm driving, whatever happened above.
        device.send(dobot_v1.build_jog(dobot_v1.JOG_RELEASE))
    return last, reason


@pytest.fixture(scope='module')
def device(request):
    port = request.config.getoption('--port')
    try:
        dev = dobot_v1.DobotV1(port, reset=True)
    except serial.SerialException as exc:
        pytest.skip(f'cannot open {port} ({exc}) - is dobot-server still running?')
    try:
        pose = _settle(dev)
        # The arm may be parked on the desk; sweeping sideways from there would drag the
        # gripper across it.
        if pose['z'] < SAFE_Z:
            dev.send(dobot_v1.build_move_to(pose['x'], pose['y'], SAFE_Z, pose['r']))
            pose = _settle(dev, quiet=1.5, limit=20.0)
            print(f'\n  lifted clear of the desk: z={pose["z"]:.2f}')
        yield dev
    finally:
        try:
            dev.send(dobot_v1.build_jog(dobot_v1.JOG_RELEASE))
        except serial.SerialException:
            pass
        dev.close()


@pytest.mark.parametrize('axis, direction, label', [
    ('y', +1, 'leftmost'),
    ('y', -1, 'rightmost'),
    ('x', +1, 'frontmost'),
    ('x', -1, 'backmost'),
    ('z', +1, 'highest'),
])
def test_sweep_to_limit(device, axis, direction, label):
    start = _home(device)
    pose, reason = _sweep(device, axis, direction)
    radius = math.hypot(pose['x'], pose['y'])
    measured[label] = {'axis': axis, 'value': pose[axis], 'radius': radius, 'reason': reason}
    print(f'\n  from x={start["x"]:.1f} y={start["y"]:.1f} z={start["z"]:.1f}')
    print(f'  {label:10} {axis}={pose[axis]:8.2f}  radius={radius:6.1f}  '
          f'x={pose["x"]:7.2f} y={pose["y"]:7.2f} z={pose["z"]:7.2f}  ({reason})')

    assert reason != 'kinematics fault', (
        f'{label}: the arm faulted its kinematics before stopping, so the configured '
        f'limit for {axis} is too generous'
    )


def test_report_measured_envelope():
    """Print the measured envelope and compare it with the configured limits."""
    if len(measured) < 5:
        pytest.skip('run the whole module so every direction is swept')

    radii = [m['radius'] for m in measured.values()]
    reach = max(radii)
    z_hi = measured['highest']['value']

    print('\n\n  measured envelope')
    print(f'    max radius : {reach:7.1f} mm   configured max {server.RADIUS_LIMITS[1]:.0f}')
    print(f'    at backmost: {measured["backmost"]["radius"]:7.1f} mm   '
          f'configured min {server.RADIUS_LIMITS[0]:.0f}')
    print(f'    z ceiling  : {z_hi:7.1f} mm   configured max {server.Z_LIMITS[1]:.0f}')
    print(f'    z floor    : {server.Z_FLOOR:7.1f} mm   measured on the desk, not swept')
    print('\n    left/right sweep: '
          f'y {measured["rightmost"]["value"]:.1f} .. {measured["leftmost"]["value"]:.1f} mm')
    print(f'    front/back sweep: x {measured["backmost"]["value"]:.1f} .. '
          f'{measured["frontmost"]["value"]:.1f} mm')

    assert server.RADIUS_LIMITS[1] <= reach + 1.0, (
        f'configured reach limit {server.RADIUS_LIMITS[1]:.0f} mm exceeds the measured '
        f'{reach:.1f} mm - the arm can be driven past its own workspace'
    )
    assert server.Z_LIMITS[1] <= z_hi + 1.0, (
        f'configured z max {server.Z_LIMITS[1]:.0f} exceeds measured {z_hi:.1f}'
    )
